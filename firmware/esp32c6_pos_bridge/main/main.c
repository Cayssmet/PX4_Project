/*
 * ESP32-C6 WiFi STA + TCP <-> UART1 透明桥（兼容 pos_link v4 双向 12B 协议）
 *
 * 拓扑：
 *   树莓派 5 (AP PiLink 192.168.50.1, TCP Server :5000)
 *       ▲▼  WiFi TCP (12 字节定长双向二进制帧)
 *   ESP32-C6 (STA, TCP Client)
 *       ▲▼  UART1 (TX=GPIO4, RX=GPIO5, 115200 8N1，纯字节透传，不补 '\n')
 *   ESP32-P4 (后续接入，本阶段不改 P4 侧代码)
 *
 * 调试辅助（通过 USB Serial/JTAG 串口）：
 *   1. 旁路只读解析 TCP 下行 0x01 UAV_POS / 0x02 FIRE_POS / 0x03 UAV_STATE 并打印；
 *   2. 串口输入 '1'..'5'（或短按板载 BOOT 键 GPIO9）主动发 3 帧 0x10 MISSION_START
 *      （相同 seq，魔数 0x5A5A）验证 C6 -> 树莓派上行通路；输入 's' 打印统计。
 *   3. 严禁定义或发送任何急停/立即降落指令（紧急接管严格走遥控器）。
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"

#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "nvs_flash.h"

#include "driver/gpio.h"
#include "driver/uart.h"

#include "lwip/sockets.h"
#include "lwip/inet.h"

/* ============ 网络与串口参数 ============ */
#define WIFI_SSID           "PiLink"
#define WIFI_PASS           "raspberry123"
#define HOST_IP             "192.168.50.1"
#define HOST_PORT           5000

#define RECV_TIMEOUT_S      3
#define SEND_TIMEOUT_S      2

/* 与 car/c6_bridge 保持引脚一致，后续直接插 P4 无需改线 */
#define BRIDGE_UART         UART_NUM_1
#define UART_TX_GPIO        4
#define UART_RX_GPIO        5
#define UART_BAUD           115200

/* ESP32-C6 开发板常见 BOOT 按键为 GPIO9（低电平有效） */
#define BOOT_BTN_GPIO       GPIO_NUM_9

/* ============ pos_link v4 12B 帧定义 ============ */
#define FRAME_LEN           12
#define FRAME_HEAD0         0xAA
#define FRAME_HEAD1         0x55
#define FRAME_TAIL0         0x0D
#define FRAME_TAIL1         0x0A

#define TYPE_UAV_POS        0x01
#define TYPE_FIRE_POS       0x02
#define TYPE_UAV_STATE      0x03
#define TYPE_MISSION_START  0x10
#define MISSION_START_MAGIC 0x5A5A

static const char *TAG = "c6_pos";

/* WiFi 事件组 */
static EventGroupHandle_t s_wifi_evt;
#define WIFI_CONNECTED_BIT  BIT0
#define WIFI_RECONNECT_BIT  BIT1

static wifi_config_t s_wc;
static bool s_bssid_locked = false;
static int  s_fail_cnt     = 0;

/* TCP 共享状态 */
static SemaphoreHandle_t s_tx_mux;
static volatile int      s_sock = -1;
static uint8_t           s_tx_seq = 0;

/* 统计计数 */
static volatile uint32_t s_rx_bytes    = 0;
static volatile uint32_t s_rx_frames   = 0;
static volatile uint32_t s_rx_bad      = 0;
static volatile uint32_t s_tx_frames   = 0;
static volatile uint32_t s_uart_rx_cnt = 0;

/* -------------------------------------------------------------------------- */
/* CRC-16/CCITT-FALSE（poly 0x1021, init 0xFFFF）                              */
/* -------------------------------------------------------------------------- */
static uint16_t crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000) {
                crc = (uint16_t)((crc << 1) ^ 0x1021);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static void build_mission_start_frame(uint8_t out[FRAME_LEN], uint8_t mission_id, uint8_t seq)
{
    out[0] = FRAME_HEAD0;
    out[1] = FRAME_HEAD1;
    out[2] = TYPE_MISSION_START;
    out[3] = seq;
    out[4] = mission_id;
    out[5] = 0x00;
    out[6] = (uint8_t)(MISSION_START_MAGIC & 0xFF);
    out[7] = (uint8_t)((MISSION_START_MAGIC >> 8) & 0xFF);
    uint16_t crc = crc16_ccitt(out, 8);
    out[8] = (uint8_t)(crc & 0xFF);
    out[9] = (uint8_t)((crc >> 8) & 0xFF);
    out[10] = FRAME_TAIL0;
    out[11] = FRAME_TAIL1;
}

/* -------------------------------------------------------------------------- */
/* 旁路只读 12B 帧解析（只打日志，绝不修改转发给 UART1 的原始字节）              */
/* -------------------------------------------------------------------------- */
static uint8_t s_snoop_buf[64];
static size_t  s_snoop_len = 0;

static void snoop_handle_frame(const uint8_t f[FRAME_LEN])
{
    uint8_t  type = f[2];
    uint8_t  seq  = f[3];
    int16_t  p1   = (int16_t)((uint16_t)f[4] | ((uint16_t)f[5] << 8));
    int16_t  p2   = (int16_t)((uint16_t)f[6] | ((uint16_t)f[7] << 8));

    if (type == TYPE_UAV_POS) {
        ESP_LOGI(TAG, "[RX 0x01 UAV_POS]   seq=%3u x=%4d y=%4d cm", seq, p1, p2);
    } else if (type == TYPE_FIRE_POS) {
        ESP_LOGW(TAG, "[RX 0x02 FIRE_POS]  seq=%3u x=%4d y=%4d cm", seq, p1, p2);
    } else if (type == TYPE_UAV_STATE) {
        uint16_t u16 = (uint16_t)p2;
        uint8_t  mission_id = (uint8_t)(u16 & 0xFF);
        uint8_t  flags      = (uint8_t)((u16 >> 8) & 0xFF);
        ESP_LOGI(TAG, "[RX 0x03 UAV_STATE] seq=%3u state=%d mission=%u flags=0x%02X",
                 seq, (int)p1, mission_id, flags);
    } else {
        ESP_LOGI(TAG, "[RX 0x%02X] seq=%3u p1=%d p2=%d", type, seq, p1, p2);
    }
}

static bool is_valid_downlink_frame(const uint8_t f[FRAME_LEN])
{
    if (f[0] != FRAME_HEAD0 || f[1] != FRAME_HEAD1) return false;
    if (f[10] != FRAME_TAIL0 || f[11] != FRAME_TAIL1) return false;
    if (f[2] != TYPE_UAV_POS && f[2] != TYPE_FIRE_POS && f[2] != TYPE_UAV_STATE) {
        return false;
    }
    uint16_t crc_rx = (uint16_t)f[8] | ((uint16_t)f[9] << 8);
    return crc16_ccitt(f, 8) == crc_rx;
}

static void snoop_feed_bytes(const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        if (s_snoop_len >= sizeof(s_snoop_buf)) {
            /* 防溢出：保留尾部 */
            memmove(s_snoop_buf, s_snoop_buf + 32, s_snoop_len - 32);
            s_snoop_len -= 32;
        }
        s_snoop_buf[s_snoop_len++] = data[i];
    }

    while (s_snoop_len >= 2) {
        /* 找帧头 AA 55 */
        size_t pos = 0;
        bool found = false;
        for (; pos + 1 < s_snoop_len; pos++) {
            if (s_snoop_buf[pos] == FRAME_HEAD0 && s_snoop_buf[pos + 1] == FRAME_HEAD1) {
                found = true;
                break;
            }
        }
        if (!found) {
            /* 只留最后一个字节，避免 0xAA 被切在两次 recv 之间 */
            s_snoop_buf[0] = s_snoop_buf[s_snoop_len - 1];
            s_snoop_len = 1;
            return;
        }
        if (pos > 0) {
            memmove(s_snoop_buf, s_snoop_buf + pos, s_snoop_len - pos);
            s_snoop_len -= pos;
        }
        if (s_snoop_len < FRAME_LEN) {
            return;
        }

        if (is_valid_downlink_frame(s_snoop_buf)) {
            s_rx_frames++;
            snoop_handle_frame(s_snoop_buf);
            memmove(s_snoop_buf, s_snoop_buf + FRAME_LEN, s_snoop_len - FRAME_LEN);
            s_snoop_len -= FRAME_LEN;
        } else {
            /* 假帧头：只丢 2 字节，防止吞掉紧邻的真帧头 */
            s_rx_bad++;
            memmove(s_snoop_buf, s_snoop_buf + 2, s_snoop_len - 2);
            s_snoop_len -= 2;
        }
    }
}

/* -------------------------------------------------------------------------- */
/* TCP 发送辅助（线程安全）                                                     */
/* -------------------------------------------------------------------------- */
static bool tcp_send_all(const uint8_t *data, size_t len)
{
    if (xSemaphoreTake(s_tx_mux, pdMS_TO_TICKS(500)) != pdTRUE) {
        return false;
    }
    bool ok = false;
    int sock = s_sock;
    if (sock >= 0) {
        size_t sent = 0;
        ok = true;
        while (sent < len) {
            int n = send(sock, data + sent, len - sent, 0);
            if (n <= 0) {
                ESP_LOGW(TAG, "TCP send 失败: n=%d errno=%d", n, errno);
                ok = false;
                break;
            }
            sent += (size_t)n;
        }
    }
    xSemaphoreGive(s_tx_mux);
    return ok;
}

static void send_mission_start_burst(uint8_t mission_id)
{
    if (mission_id < 1 || mission_id > 5) {
        return;
    }
    uint8_t seq = s_tx_seq++;
    uint8_t frame[FRAME_LEN];
    build_mission_start_frame(frame, mission_id, seq);

    uint8_t burst[FRAME_LEN * 3];
    memcpy(burst,                 frame, FRAME_LEN);
    memcpy(burst + FRAME_LEN,     frame, FRAME_LEN);
    memcpy(burst + FRAME_LEN * 2, frame, FRAME_LEN);

    if (tcp_send_all(burst, sizeof(burst))) {
        s_tx_frames += 3;
        ESP_LOGI(TAG, "[TX 0x10 MISSION_START] mission_id=%u seq=%u ×3 (magic=0x5A5A)",
                 mission_id, seq);
    } else {
        ESP_LOGW(TAG, "TCP 未连接，无法发送 MISSION_START(%u)", mission_id);
    }
}

/* -------------------------------------------------------------------------- */
/* UART1 初始化与 UART -> TCP 透明转发                                          */
/* -------------------------------------------------------------------------- */
static void uart_bridge_init(void)
{
    const uart_config_t cfg = {
        .baud_rate  = UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(BRIDGE_UART, 2048, 2048, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(BRIDGE_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(BRIDGE_UART, UART_TX_GPIO, UART_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "UART1 就绪：TX=GPIO%d RX=GPIO%d %d 8N1（纯字节透传）",
             UART_TX_GPIO, UART_RX_GPIO, UART_BAUD);
}

static void uart_to_tcp_task(void *arg)
{
    (void)arg;
    uint8_t buf[128];
    for (;;) {
        int n = uart_read_bytes(BRIDGE_UART, buf, sizeof(buf), pdMS_TO_TICKS(50));
        if (n > 0) {
            s_uart_rx_cnt += (uint32_t)n;
            if (s_sock >= 0) {
                tcp_send_all(buf, (size_t)n);
            }
        }
    }
}

/* -------------------------------------------------------------------------- */
/* 控制台命令 + BOOT 键测试任务（方便无 P4 时直接测 C6 -> 派上行）               */
/* -------------------------------------------------------------------------- */
static void console_and_btn_task(void *arg)
{
    (void)arg;
    gpio_config_t io_cfg = {
        .pin_bit_mask = (1ULL << BOOT_BTN_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_cfg);

    int last_btn = 1;
    for (;;) {
        /* 1) USB 串口按键：输入 '1'..'5' 发 MISSION_START，'s' 打状态 */
        int ch = getchar();
        if (ch >= '1' && ch <= '5') {
            send_mission_start_burst((uint8_t)(ch - '0'));
        } else if (ch == 's' || ch == 'S') {
            bool wifi_ok = (xEventGroupGetBits(s_wifi_evt) & WIFI_CONNECTED_BIT) != 0;
            ESP_LOGI(TAG, "状态：WiFi=%s TCP=%s RX_bytes=%lu RX_ok=%lu RX_bad=%lu TX_frames=%lu UART_rx=%lu",
                     wifi_ok ? "OK" : "DOWN",
                     (s_sock >= 0) ? "CONNECTED" : "DISCONNECTED",
                     (unsigned long)s_rx_bytes,
                     (unsigned long)s_rx_frames,
                     (unsigned long)s_rx_bad,
                     (unsigned long)s_tx_frames,
                     (unsigned long)s_uart_rx_cnt);
        }

        /* 2) 板载 BOOT 键（GPIO9 下降沿）发送任务 1 */
        int btn = gpio_get_level(BOOT_BTN_GPIO);
        if (last_btn == 1 && btn == 0) {
            vTaskDelay(pdMS_TO_TICKS(30)); /* 消抖 */
            if (gpio_get_level(BOOT_BTN_GPIO) == 0) {
                ESP_LOGI(TAG, "检测到 BOOT 键按下，测试发送 MISSION_START(1)");
                send_mission_start_burst(1);
            }
        }
        last_btn = btn;

        vTaskDelay(pdMS_TO_TICKS(40));
    }
}

/* -------------------------------------------------------------------------- */
/* WiFi STA（含 reason=211 WPA_PSK 门槛 + BSSID 扫描锁定 + 独立重连任务）       */
/* -------------------------------------------------------------------------- */
static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        ESP_LOGI(TAG, "WiFi STA 已启动");
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *d = (wifi_event_sta_disconnected_t *)data;
        xEventGroupClearBits(s_wifi_evt, WIFI_CONNECTED_BIT);
        s_fail_cnt++;
        ESP_LOGW(TAG, "WiFi 断开 reason=%d，连续失败 %d 次，通知重连任务", d->reason, s_fail_cnt);

        if (s_bssid_locked && s_fail_cnt >= 5) {
            s_wc.sta.bssid_set = 0;
            memset(s_wc.sta.bssid, 0, 6);
            s_wc.sta.channel = 0;
            esp_wifi_set_config(WIFI_IF_STA, &s_wc);
            s_bssid_locked = false;
            s_fail_cnt = 0;
            ESP_LOGW(TAG, "连续失败 5 次，解除 BSSID 锁定，改为按 SSID 扫描");
        }
        xEventGroupSetBits(s_wifi_evt, WIFI_RECONNECT_BIT);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "拿到 IP: " IPSTR, IP2STR(&e->ip_info.ip));
        s_fail_cnt = 0;
        xEventGroupClearBits(s_wifi_evt, WIFI_RECONNECT_BIT);
        xEventGroupSetBits(s_wifi_evt, WIFI_CONNECTED_BIT);
    }
}

static void wifi_reconnect_task(void *arg)
{
    (void)arg;
    for (;;) {
        xEventGroupWaitBits(s_wifi_evt, WIFI_RECONNECT_BIT, pdTRUE, pdTRUE, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(1000));
        if ((xEventGroupGetBits(s_wifi_evt) & WIFI_CONNECTED_BIT) == 0) {
            ESP_LOGI(TAG, "尝试重连 %s ...", WIFI_SSID);
            esp_wifi_connect();
        }
    }
}

static bool find_target_ap(wifi_ap_record_t *out)
{
    wifi_scan_config_t sc = { 0 };
    sc.show_hidden = true;

    ESP_LOGI(TAG, "===== 扫描周围 AP =====");
    esp_err_t err = esp_wifi_scan_start(&sc, true);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "扫描失败: %s", esp_err_to_name(err));
        return false;
    }

    uint16_t num = 0;
    esp_wifi_scan_get_ap_num(&num);
    if (num == 0) {
        ESP_LOGW(TAG, "未扫到任何 AP");
        return false;
    }
    if (num > 20) num = 20;

    wifi_ap_record_t *recs = calloc(num, sizeof(wifi_ap_record_t));
    if (!recs) return false;
    esp_wifi_scan_get_ap_records(&num, recs);

    bool found = false;
    for (int i = 0; i < num; i++) {
        int mine = (strcmp((char *)recs[i].ssid, WIFI_SSID) == 0);
        ESP_LOGI(TAG, "  [%d]%s ssid=\"%s\" rssi=%d ch=%d auth=%d",
                 i, mine ? " <==" : "",
                 (char *)recs[i].ssid, recs[i].rssi, recs[i].primary, (int)recs[i].authmode);
        if (mine && !found) {
            *out = recs[i];
            found = true;
        }
    }
    free(recs);
    return found;
}

/* -------------------------------------------------------------------------- */
/* TCP 客户端连接与接收循环                                                     */
/* -------------------------------------------------------------------------- */
static int tcp_connect(void)
{
    int sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (sock < 0) {
        ESP_LOGE(TAG, "socket() 失败 errno=%d", errno);
        return -1;
    }

    struct timeval rtv = { .tv_sec = RECV_TIMEOUT_S, .tv_usec = 0 };
    struct timeval stv = { .tv_sec = SEND_TIMEOUT_S, .tv_usec = 0 };
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &rtv, sizeof(rtv));
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &stv, sizeof(stv));

    int yes = 1;
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
    setsockopt(sock, SOL_SOCKET, SO_KEEPALIVE, &yes, sizeof(yes));

    struct sockaddr_in dest = { 0 };
    dest.sin_family      = AF_INET;
    dest.sin_port        = htons(HOST_PORT);
    dest.sin_addr.s_addr = inet_addr(HOST_IP);

    if (connect(sock, (struct sockaddr *)&dest, sizeof(dest)) != 0) {
        ESP_LOGW(TAG, "TCP 连接 %s:%d 失败 errno=%d（树莓派 pos_link 起了吗？）",
                 HOST_IP, HOST_PORT, errno);
        close(sock);
        return -1;
    }

    ESP_LOGI(TAG, "TCP 已连接 %s:%d！串口输入 '1'..'5' 可测上行 MISSION_START，'s' 看统计",
             HOST_IP, HOST_PORT);
    return sock;
}

static void tcp_rx_task(void *arg)
{
    (void)arg;
    uint8_t buf[128];

    for (;;) {
        if (s_sock < 0) {
            xEventGroupWaitBits(s_wifi_evt, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
            int sock = tcp_connect();
            if (sock < 0) {
                vTaskDelay(pdMS_TO_TICKS(2000));
                continue;
            }
            xSemaphoreTake(s_tx_mux, portMAX_DELAY);
            s_sock = sock;
            xSemaphoreGive(s_tx_mux);
            s_snoop_len = 0;
        }

        int n = recv(s_sock, buf, sizeof(buf), 0);
        if (n > 0) {
            s_rx_bytes += (uint32_t)n;
            /* 1) 纯字节透传到 UART1（绝不补 '\n'） */
            uart_write_bytes(BRIDGE_UART, buf, n);
            /* 2) 旁路只读解析打印，方便 USB 串口实时验收 */
            snoop_feed_bytes(buf, (size_t)n);
        } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            ESP_LOGW(TAG, "%d 秒无下行数据（累计好帧 %lu / 坏帧 %lu）",
                     RECV_TIMEOUT_S, (unsigned long)s_rx_frames, (unsigned long)s_rx_bad);
        } else {
            ESP_LOGW(TAG, "TCP 断开（n=%d errno=%d），1 秒后重连", n, errno);
            xSemaphoreTake(s_tx_mux, portMAX_DELAY);
            int old = s_sock;
            s_sock = -1;
            xSemaphoreGive(s_tx_mux);
            if (old >= 0) {
                close(old);
            }
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
}

/* -------------------------------------------------------------------------- */
/* 主入口                                                                       */
/* -------------------------------------------------------------------------- */
void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    s_wifi_evt = xEventGroupCreate();
    s_tx_mux   = xSemaphoreCreateMutex();

    uart_bridge_init();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    memset(&s_wc, 0, sizeof(s_wc));
    memcpy(s_wc.sta.ssid, WIFI_SSID, strlen(WIFI_SSID));
    memcpy(s_wc.sta.password, WIFI_PASS, strlen(WIFI_PASS));
    /* ★ 必须显式写 WIFI_AUTH_WPA_PSK，避开树莓派 PiLink 热点 reason=211 */
    s_wc.sta.threshold.authmode = WIFI_AUTH_WPA_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &s_wc));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    wifi_ap_record_t target;
    if (find_target_ap(&target)) {
        ESP_LOGI(TAG, "找到 %s: ch=%d rssi=%d，锁定 BSSID", WIFI_SSID, target.primary, target.rssi);
        s_wc.sta.bssid_set = 1;
        memcpy(s_wc.sta.bssid, target.bssid, 6);
        s_wc.sta.channel = target.primary;
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &s_wc));
        s_bssid_locked = true;
    } else {
        ESP_LOGW(TAG, "首次扫描未找到 %s，继续按 SSID 连接", WIFI_SSID);
    }

    xTaskCreate(wifi_reconnect_task,  "wifi_reconn", 3072, NULL, 4, NULL);
    xTaskCreate(tcp_rx_task,          "tcp_rx",      4096, NULL, 5, NULL);
    xTaskCreate(uart_to_tcp_task,     "uart2tcp",    3072, NULL, 5, NULL);
    xTaskCreate(console_and_btn_task, "console_cmd", 3072, NULL, 3, NULL);

    ESP_LOGI(TAG, "开始连接 %s ...", WIFI_SSID);
    esp_wifi_connect();
}
