/**
 * @file    main.c
 * @brief   ESP32-C6 —— 树莓派 TCP 桥（协议 v4）
 *
 * 文档：docs/protocols/CAR_RPI_PROTOCOL_v4.md
 *
 * 职责：**纯字节透传**，不解析协议、不补 '\n'、不改任何字节。
 *
 *   树莓派 AP: PiLink / 192.168.50.1:5000 (TCP Server)
 *        ▲ │  TCP 长连接，TCP_NODELAY + SO_KEEPALIVE
 *        │ ▼
 *   本机 ESP32-C6 (STA, TCP Client)
 *        │ ▲  UART1 115200 8N1
 *        ▼ │
 *   ESP32-P4 (解析 12B 帧)
 *
 * 为什么 C6 什么都不解析：以后扩展帧类型只改树莓派和 P4 两端，C6 固件零改动。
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
#include "lwip/tcp.h"
#include "sys/select.h"

#include "driver/uart.h"

static const char *TAG = "c6";

/* ---------------- 配置（协议 §2） ---------------- */
#define WIFI_SSID       "PiLink"
#define WIFI_PASS       "raspberry123"

#define SERVER_IP       "192.168.50.1"
#define SERVER_PORT     5000

#define BRIDGE_UART     UART_NUM_1
#define UART_TX_GPIO    4
#define UART_RX_GPIO    5
#define UART_BAUD       115200

static volatile bool     s_wifi_connected = false;
static volatile bool     s_need_reconnect = false;
static volatile bool     s_tcp_connected  = false;
static volatile uint32_t s_rx_bytes = 0;
static volatile uint32_t s_tx_bytes = 0;

/* ------------------------------------------------------------------------ */
/* 事件回调：只置标志，绝不在这里延时或阻塞                                  */
/* ------------------------------------------------------------------------ */
static void event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;

    if (base == WIFI_EVENT) {
        if (id == WIFI_EVENT_STA_START) {
            esp_wifi_connect();
        } else if (id == WIFI_EVENT_STA_CONNECTED) {
            ESP_LOGI(TAG, "已连上热点 %s", WIFI_SSID);
        } else if (id == WIFI_EVENT_STA_DISCONNECTED) {
            s_wifi_connected = false;
            s_need_reconnect = true;      /* 交给重连任务处理，回调里不 delay */
            ESP_LOGW(TAG, "热点断开，等待重连");
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = (const ip_event_got_ip_t *)data;
        s_wifi_connected = true;
        s_need_reconnect = false;
        ESP_LOGI(TAG, "拿到 IP：" IPSTR "，即将连接 %s:%d",
                 IP2STR(&e->ip_info.ip), SERVER_IP, SERVER_PORT);
    }
}

static void wifi_start_sta(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    const wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               event_handler, NULL));

    wifi_config_t cfg = { 0 };
    strncpy((char *)cfg.sta.ssid, WIFI_SSID, sizeof(cfg.sta.ssid) - 1);
    strncpy((char *)cfg.sta.password, WIFI_PASS, sizeof(cfg.sta.password) - 1);
    /* 协议 §7.2：必须显式设 WPA_PSK，否则连 NetworkManager 热点会 reason=211 */
    cfg.sta.threshold.authmode = WIFI_AUTH_WPA_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));      /* 关省电，降延迟 */
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "STA 启动：SSID=%s，目标 %s:%d", WIFI_SSID, SERVER_IP, SERVER_PORT);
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
    ESP_ERROR_CHECK(uart_driver_install(BRIDGE_UART, 2048, 1024, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(BRIDGE_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(BRIDGE_UART, UART_TX_GPIO, UART_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "UART1 就绪：TX=%d RX=%d %d 8N1（纯字节透传）",
             UART_TX_GPIO, UART_RX_GPIO, UART_BAUD);
}

/* ------------------------------------------------------------------------ */
/* 重连任务：退避重连，不在回调里干活                                        */
/* ------------------------------------------------------------------------ */
static void reconnect_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (s_need_reconnect && !s_wifi_connected) {
            vTaskDelay(pdMS_TO_TICKS(1500));
            s_need_reconnect = false;
            ESP_LOGI(TAG, "重连热点……");
            esp_wifi_connect();
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

/* ------------------------------------------------------------------------ */
/* TCP 桥：连接 192.168.50.1:5000，双向原样转发                              */
/* ------------------------------------------------------------------------ */
static void tcp_bridge_task(void *arg)
{
    (void)arg;
    uint8_t buf[256];
    int backoff_ms = 1000;

    for (;;) {
        if (!s_wifi_connected) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        const int sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (sock < 0) {
            vTaskDelay(pdMS_TO_TICKS(backoff_ms));
            continue;
        }

        const int one = 1;
        setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        setsockopt(sock, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));

        struct sockaddr_in dst;
        memset(&dst, 0, sizeof(dst));
        dst.sin_family = AF_INET;
        dst.sin_port = htons(SERVER_PORT);
        inet_pton(AF_INET, SERVER_IP, &dst.sin_addr);

        if (connect(sock, (struct sockaddr *)&dst, sizeof(dst)) != 0) {
            close(sock);
            ESP_LOGW(TAG, "连不上 %s:%d，%d ms 后重试", SERVER_IP, SERVER_PORT, backoff_ms);
            vTaskDelay(pdMS_TO_TICKS(backoff_ms));
            backoff_ms = (backoff_ms < 8000) ? backoff_ms * 2 : 8000;
            continue;
        }

        backoff_ms = 1000;
        s_tcp_connected = true;
        ESP_LOGI(TAG, "TCP 已连上树莓派 %s:%d", SERVER_IP, SERVER_PORT);

        while (1) {
            fd_set rfds;
            FD_ZERO(&rfds);
            FD_SET(sock, &rfds);
            struct timeval tv = { .tv_sec = 0, .tv_usec = 50000 };

            const int sel = select(sock + 1, &rfds, NULL, NULL, &tv);

            if (sel > 0 && FD_ISSET(sock, &rfds)) {
                const int n = recv(sock, buf, sizeof(buf), 0);
                if (n <= 0) {
                    ESP_LOGW(TAG, "TCP 断开（recv=%d）", n);
                    break;
                }
                uart_write_bytes(BRIDGE_UART, buf, n);   /* 原样，不补 '\n' */
                s_rx_bytes += n;
            } else if (sel < 0) {
                ESP_LOGW(TAG, "select 出错，重连");
                break;
            }

            /* 上行：P4 发来的字节原样送 TCP */
            const int m = uart_read_bytes(BRIDGE_UART, buf, sizeof(buf), 0);
            if (m > 0) {
                if (send(sock, buf, m, 0) < 0) {
                    ESP_LOGW(TAG, "发送失败，重连");
                    break;
                }
                s_tx_bytes += m;
            }
        }

        s_tcp_connected = false;
        close(sock);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* ------------------------------------------------------------------------ */
/* 状态日志                                                                  */
/* ------------------------------------------------------------------------ */
static void status_task(void *arg)
{
    (void)arg;
    uint32_t last_rx = 0;
    uint32_t last_tx = 0;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        const uint32_t rx = s_rx_bytes;
        const uint32_t tx = s_tx_bytes;

        if (rx == last_rx && tx == last_tx) {
            ESP_LOGW(TAG, "5 秒无数据（WIFI %s / TCP %s）累计 收%lu 发%lu 字节",
                     s_wifi_connected ? "OK" : "断",
                     s_tcp_connected ? "OK" : "断",
                     (unsigned long)rx, (unsigned long)tx);
        } else {
            ESP_LOGI(TAG, "累计 收 %lu / 发 %lu 字节（WIFI %s / TCP %s）",
                     (unsigned long)rx, (unsigned long)tx,
                     s_wifi_connected ? "OK" : "断",
                     s_tcp_connected ? "OK" : "断");
        }
        last_rx = rx;
        last_tx = tx;
    }
}

/* ------------------------------------------------------------------------ */
void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    uart_bridge_init();
    wifi_start_sta();

    xTaskCreate(reconnect_task,  "reconn", 3072, NULL, 4, NULL);
    xTaskCreate(tcp_bridge_task, "tcp",    4096, NULL, 5, NULL);
    xTaskCreate(status_task,     "status", 3072, NULL, 3, NULL);
}
