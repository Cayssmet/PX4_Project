/**
 * @file    link.c
 * @brief   与 ESP32-C6 的串口链路
 *
 * 帧格式（文本行，115200 8N1，\n 结尾）：
 *   FIRE,<x_dm>,<y_dm>    火源坐标
 *   PING                  心跳
 *
 * 设计取舍：
 *   - 用文本不用二进制：现场拿串口助手就能直接看收发内容，出问题一眼定位
 *   - 不做 CRC：UART 只有 10cm 板间线，误码率极低；加上坐标范围和格式校验，
 *     万一错一位，strtof 解析失败或被范围检查丢掉，不会把车带偏
 *   - 收到坐标只缓存，不直接调导航（导航是阻塞的，会把接收任务卡住）
 */

#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/uart.h"
#include "esp_log.h"

#include "car_board.h"
#include "link.h"
#include "nav_map.h"

static const char *TAG = "link";

#define LINK_UART_NUM       UART_NUM_1
#define LINK_LINE_MAX       80

static link_fire_t      s_fire;
static volatile uint32_t s_fire_seq = 0;      /* 每收到一帧坐标 +1 */
static uint32_t         s_fire_taken = 0;     /* 已经被上层取走到第几帧 */
static volatile TickType_t s_last_rx = 0;
static volatile uint32_t s_lines = 0;

/* ------------------------------------------------------------------------ */
/* 解析                                                                      */
/* ------------------------------------------------------------------------ */

static bool parse_float(char **p, float *out)
{
    char *end = NULL;
    const float v = strtof(*p, &end);
    if (end == *p) {
        return false;
    }
    *p = end;
    *out = v;
    return true;
}

static void handle_line(char *s)
{
    s_last_rx = xTaskGetTickCount();
    s_lines++;

    if (strncmp(s, "FIRE,", 5) == 0) {
        char *p = s + 5;
        float x = 0.0f;
        float y = 0.0f;

        if (!parse_float(&p, &x) || *p != ',') {
            ESP_LOGW(TAG, "坐标格式不对：%s", s);
            return;
        }
        p++;
        if (!parse_float(&p, &y)) {
            ESP_LOGW(TAG, "坐标格式不对：%s", s);
            return;
        }
        if (x < 0.0f || x > NAV_FIELD_W_DM || y < 0.0f || y > NAV_FIELD_H_DM) {
            ESP_LOGW(TAG, "坐标越界，忽略：(%.1f, %.1f)", (double)x, (double)y);
            return;
        }

        s_fire.x_dm = x;
        s_fire.y_dm = y;
        s_fire_seq++;
        ESP_LOGI(TAG, "火源坐标 (%.2f, %.2f) dm", (double)x, (double)y);
    } else if (strncmp(s, "PING", 4) == 0) {
        /* 心跳：回一个 PONG，树莓派收到就说明「上行 + 下行」两条路都是通的。
         * 这是整套链路最快的一次性自检：发 PING 有 PONG 回来 = 全通。 */
        uart_write_bytes(LINK_UART_NUM, "PONG\n", 5);
    }
    /* 其它行直接忽略（C6 可能夹带自己的日志） */
}

static void feed_byte(uint8_t c)
{
    static char line[LINK_LINE_MAX];
    static int len = 0;

    if (c == '\n' || c == '\r') {
        if (len > 0) {
            line[len] = '\0';
            handle_line(line);
            len = 0;
        }
        return;
    }
    if (len < LINK_LINE_MAX - 1) {
        line[len++] = (char)c;
    } else {
        len = 0;            /* 超长：当成噪声丢掉，重新对齐 */
    }
}

/* ------------------------------------------------------------------------ */
/* 接收任务                                                                  */
/* ------------------------------------------------------------------------ */
static void link_task(void *arg)
{
    (void)arg;
    uint8_t buf[64];

    for (;;) {
        const int n = uart_read_bytes(LINK_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(20));
        for (int i = 0; i < n; i++) {
            feed_byte(buf[i]);
        }
    }
}

void link_start(void)
{
    const uart_config_t cfg = {
        .baud_rate  = LINK_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(LINK_UART_NUM, 2048, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART 驱动安装失败：%s", esp_err_to_name(err));
        return;
    }
    err = uart_param_config(LINK_UART_NUM, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART 参数配置失败：%s", esp_err_to_name(err));
        return;
    }
    err = uart_set_pin(LINK_UART_NUM, LINK_PIN_TX, LINK_PIN_RX,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART 引脚映射失败：%s", esp_err_to_name(err));
        return;
    }

    ESP_LOGI(TAG, "链路就绪：UART1 TX=IO%d RX=IO%d %d 8N1，超时 %d ms",
             LINK_PIN_TX, LINK_PIN_RX, LINK_BAUD, LINK_TIMEOUT_MS);

    if (xTaskCreate(link_task, "link", 3072, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "链路接收任务创建失败");
    }
}

/* ------------------------------------------------------------------------ */
/* 对外查询                                                                  */
/* ------------------------------------------------------------------------ */

bool link_take_fire(link_fire_t *out)
{
    if (s_fire_seq == s_fire_taken) {
        return false;
    }
    s_fire_taken = s_fire_seq;
    if (out != NULL) {
        *out = s_fire;
    }
    return true;
}

bool link_peek_fire(link_fire_t *out)
{
    if (s_fire_seq == 0) {
        return false;
    }
    if (out != NULL) {
        *out = s_fire;
    }
    return true;
}

bool link_is_alive(void)
{
    if (s_last_rx == 0) {
        return false;
    }
    const TickType_t dt = xTaskGetTickCount() - s_last_rx;
    return (dt * portTICK_PERIOD_MS) < LINK_TIMEOUT_MS;
}

uint32_t link_line_count(void)
{
    return s_lines;
}
