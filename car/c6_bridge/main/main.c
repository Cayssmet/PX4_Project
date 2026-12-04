/**
 * @file    main.c
 * @brief   ESP32-C6 —— WiFi 热点 + UDP <-> UART 透明桥
 *
 * 拓扑：
 *
 *   树莓派(STA)  --WiFi-->  ESP32-C6(SoftAP, 192.168.4.1:3333)  --UART-->  ESP32-P4
 *
 * 职责只有三件：
 *   1. 开热点，让树莓派连进来（现场没有路由器，所以车自己当 AP）
 *   2. 收到 UDP 包 -> 原样加换行 -> 写 UART
 *   3. UART 收到字节 -> 原样发回最后一个给过包的树莓派（"回复发送方"）
 *
 * 故意不做协议解析：C6 不认识 FIRE/PING，P4 那边解析。这样换协议只改两端。
 *
 * 接线：
 *   C6 GPIO4 (TX) -> P4 IO23 (RX)
 *   C6 GPIO5 (RX) <- P4 IO16 (TX)
 *   GND 共地，3.3V 各自供电（C6 峰值 350mA，最好单独稳 3.3V）
 */

#include <string.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"

#include "lwip/sockets.h"
#include "lwip/inet.h"

#include "driver/uart.h"

static const char *TAG = "c6";

/* ---------------- 配置 ---------------- */
#define WIFI_SSID       "FIRE-CAR"
#define WIFI_PASS       "12345678"      /* 至少 8 位，WPA2 */
#define WIFI_CHANNEL    6               /* 现场干扰大就换 1 或 11 */

#define UDP_PORT        3333            /* 树莓派往 192.168.4.1:3333 发 */

#define BRIDGE_UART     UART_NUM_1
#define UART_TX_GPIO    4
#define UART_RX_GPIO    5
#define UART_BAUD       115200

static int              s_sock = -1;
static struct sockaddr_in s_peer;       /* 最后一个发过包的树莓派 */
static volatile bool    s_have_peer = false;
static volatile uint32_t s_rx_pkts = 0;   /* 收了多少 UDP 包 */
static volatile uint32_t s_tx_pkts = 0;   /* 从 UART 收了多少段、回了多少次 */

/* ------------------------------------------------------------------------ */
/* WiFi 事件                                                                 */
/* ------------------------------------------------------------------------ */
static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)data;

    if (base != WIFI_EVENT) {
        return;
    }
    if (id == WIFI_EVENT_AP_STACONNECTED) {
        ESP_LOGI(TAG, "客户端已连接");
    } else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
        ESP_LOGW(TAG, "客户端断开");
        s_have_peer = false;
    }
}

static void wifi_start_ap(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    const wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               wifi_event_handler, NULL));

    wifi_config_t ap_cfg = {
        .ap = {
            .ssid            = WIFI_SSID,
            .ssid_len        = strlen(WIFI_SSID),
            .password        = WIFI_PASS,
            .channel         = WIFI_CHANNEL,
            .max_connection  = 2,
            .authmode        = WIFI_AUTH_WPA2_PSK,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));   /* 热点关省电，降低延迟 */
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "热点已开：SSID=%s 密码=%s 信道=%d，车 IP=192.168.4.1:%d",
             WIFI_SSID, WIFI_PASS, WIFI_CHANNEL, UDP_PORT);

    /* 把热点自己的 IP 打出来，确认确实是 192.168.4.1（不是 192.168.5.1 之类） */
    esp_netif_t *ap = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    if (ap != NULL) {
        esp_netif_ip_info_t ip = { 0 };
        if (esp_netif_get_ip_info(ap, &ip) == ESP_OK) {
            ESP_LOGI(TAG, "热点实际 IP：%s，网关 %s",
                     ip4addr_ntoa((const ip4_addr_t *)&ip.ip),
                     ip4addr_ntoa((const ip4_addr_t *)&ip.gw));
        }
    }
}

/* ------------------------------------------------------------------------ */
/* UART                                                                      */
/* ------------------------------------------------------------------------ */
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
    ESP_LOGI(TAG, "UART1 就绪：TX=%d RX=%d %d 8N1", UART_TX_GPIO, UART_RX_GPIO, UART_BAUD);
}

/* ------------------------------------------------------------------------ */
/* 任务 1：UDP -> UART                                                       */
/* ------------------------------------------------------------------------ */
static void udp_to_uart_task(void *arg)
{
    (void)arg;

    char buf[160];

    for (;;) {
        struct sockaddr_in from;
        socklen_t from_len = sizeof(from);

        const int n = recvfrom(s_sock, buf, sizeof(buf) - 1, 0,
                               (struct sockaddr *)&from, &from_len);
        if (n <= 0) {
            continue;
        }

        /* 记住对方，回程要用 */
        if (!s_have_peer) {
            ESP_LOGI(TAG, "收到第一个包，来自 %s:%d", inet_ntoa(from.sin_addr), ntohs(from.sin_port));
        }
        s_peer = from;
        s_have_peer = true;
        s_rx_pkts++;

        /* 保证以换行结尾，P4 是按行解析的 */
        if (buf[n - 1] != '\n') {
            buf[n] = '\n';
            uart_write_bytes(BRIDGE_UART, buf, n + 1);
        } else {
            uart_write_bytes(BRIDGE_UART, buf, n);
        }

        ESP_LOGD(TAG, "UDP %d 字节 -> UART", n);
    }
}

/* ------------------------------------------------------------------------ */
/* 任务 2：UART -> UDP                                                       */
/* ------------------------------------------------------------------------ */
static void uart_to_udp_task(void *arg)
{
    (void)arg;

    uint8_t buf[160];

    for (;;) {
        const int n = uart_read_bytes(BRIDGE_UART, buf, sizeof(buf), pdMS_TO_TICKS(50));
        if (n <= 0 || !s_have_peer) {
            continue;
        }
        sendto(s_sock, buf, n, 0, (const struct sockaddr *)&s_peer, sizeof(s_peer));
        s_tx_pkts++;
    }
}

/* ------------------------------------------------------------------------ */
/* 任务 3：每 5 秒报一次流量，现场排查时一眼看出卡在哪一段                   */
/* ------------------------------------------------------------------------ */
static void status_task(void *arg)
{
    (void)arg;
    uint32_t last_rx = 0;
    uint32_t last_tx = 0;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        const uint32_t rx = s_rx_pkts;
        const uint32_t tx = s_tx_pkts;

        /* 有多少客户端连在热点上——0 个就说明电脑压根没连进来，
         * 不用再怀疑端口和防火墙。 */
        wifi_sta_list_t clients = { 0 };
        const int n_sta = (esp_wifi_ap_get_sta_list(&clients) == ESP_OK) ? clients.num : -1;

        if (rx == last_rx && tx == last_tx) {
            ESP_LOGW(TAG, "5 秒无数据（收 %lu / 回 %lu），热点在线客户端 %d 个",
                     (unsigned long)rx, (unsigned long)tx, n_sta);
            if (n_sta == 0) {
                ESP_LOGW(TAG, "  -> 没有设备连上热点，先解决 WiFi 连接");
            } else {
                ESP_LOGW(TAG, "  -> 有设备连着但没发包：IP 发错了 / 防火墙 / 代理软件劫持了 UDP");
            }
        } else {
            ESP_LOGI(TAG, "累计：WiFi->串口 %lu 包，串口->WiFi %lu 次，客户端 %d 个",
                     (unsigned long)rx, (unsigned long)tx, n_sta);
        }
        last_rx = rx;
        last_tx = tx;
    }
}

/* ------------------------------------------------------------------------ */
/* 主流程                                                                    */
/* ------------------------------------------------------------------------ */
void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    wifi_start_ap();
    uart_bridge_init();

    s_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s_sock < 0) {
        ESP_LOGE(TAG, "UDP socket 创建失败");
        return;
    }

    const struct sockaddr_in local = {
        .sin_family      = AF_INET,
        .sin_port        = htons(UDP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(s_sock, (const struct sockaddr *)&local, sizeof(local)) < 0) {
        ESP_LOGE(TAG, "UDP 端口 %d 绑定失败", UDP_PORT);
        return;
    }
    ESP_LOGI(TAG, "UDP 已监听 %d，等待树莓派发数据", UDP_PORT);

    xTaskCreate(udp_to_uart_task, "udp2uart", 4096, NULL, 5, NULL);
    xTaskCreate(uart_to_udp_task, "uart2udp", 4096, NULL, 5, NULL);
    xTaskCreate(status_task,      "status",   3072, NULL, 3, NULL);
}
