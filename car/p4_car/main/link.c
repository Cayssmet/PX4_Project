/**
 * @file    link.c
 * @brief   树莓派通信链路：12 字节定长二进制帧（协议 v4）
 *
 * 帧格式（全部小端）：
 *   [0..1]  AA 55
 *   [2]     TYPE      0x01 UAV_POS / 0x02 FIRE_POS / 0x03 UAV_STATE / 0x10 MISSION_START
 *   [3]     seq       0..255 循环
 *   [4..5]  p1        int16
 *   [6..7]  p2        int16
 *   [8..9]  crc16     CRC-16/CCITT-FALSE，覆盖 [0..7]
 *   [10..11] 0D 0A
 *
 * 防吞帧铁律（协议 §3.2）：任何一项校验失败，只移出前 2 字节假帧头再重搜，
 * 绝不能整段丢 12 字节，否则紧邻假帧头的真帧会被一起吞掉。
 */

#include <string.h>
#include <stdlib.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/uart.h"
#include "esp_log.h"

#include "car_board.h"
#include "link.h"

static const char *TAG = "link";

#define LINK_UART_NUM     UART_NUM_1
#define FRAME_LEN         12
#define RX_RING_MAX       256
#define LINK_TRACK_MAX    64

/* ========================================================================= */
/* 状态                                                                      */
/* ========================================================================= */
static link_uav_pos_t   s_uav;
static link_uav_state_t s_state;
static link_fire_t      s_fire;
static float            s_fire_last_x;
static float            s_fire_last_y;
static TickType_t       s_fire_last_time;

static volatile uint32_t s_fire_seq = 0;      /* 每收到一帧新火源 +1 */
static uint32_t          s_fire_taken = 0;
static volatile uint32_t s_last_rx = 0;
static volatile uint32_t s_frames = 0;
static volatile uint32_t s_errors = 0;
static uint8_t           s_tx_seq = 0;

/* 航迹环形缓冲（单位 dm） */
static float s_track[LINK_TRACK_MAX][2];
static int   s_track_head = 0;
static int   s_track_count = 0;

/* ========================================================================= */
/* CRC-16/CCITT-FALSE：poly 0x1021, init 0xFFFF, 不反射, 不异或             */
/* ========================================================================= */
static uint16_t crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                                 : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* ========================================================================= */
/* 航迹 / 航程                                                               */
/* ========================================================================= */
static void track_reset(void)
{
    s_track_head = 0;
    s_track_count = 0;
    s_uav.odo_dm = 0.0f;
}

static void track_push(float x, float y)
{
    s_track[s_track_head][0] = x;
    s_track[s_track_head][1] = y;
    s_track_head = (s_track_head + 1) % LINK_TRACK_MAX;
    if (s_track_count < LINK_TRACK_MAX) {
        s_track_count++;
    }
}

/* ========================================================================= */
/* 下行帧处理                                                                */
/* ========================================================================= */
static void on_uav_pos(int16_t x_cm, int16_t y_cm)
{
    const float x = (float)x_cm / 10.0f;
    const float y = (float)y_cm / 10.0f;

    if (!s_uav.valid) {
        track_reset();
        s_uav.valid = true;
        s_uav.x_dm = x;
        s_uav.y_dm = y;
        track_push(x, y);
        ESP_LOGI(TAG, "无人机首个坐标 (%.1f, %.1f) dm", (double)x, (double)y);
        return;
    }

    const float dx = x - s_uav.x_dm;
    const float dy = y - s_uav.y_dm;
    const float dist = sqrtf(dx * dx + dy * dy);

    s_uav.x_dm = x;
    s_uav.y_dm = y;

    /* 协议 §4.2：相邻点位移 > 0.3dm 才计入航程，防悬停噪声堆叠 */
    if (dist > 0.3f) {
        s_uav.odo_dm += dist;
        track_push(x, y);
    }
}

static void on_fire_pos(int16_t x_cm, int16_t y_cm)
{
    const float x = (float)x_cm / 10.0f;
    const float y = (float)y_cm / 10.0f;
    const TickType_t now = xTaskGetTickCount();

    /* 协议 §4.3：同一火源 5 帧只算一次（距离 < 0.2dm 且间隔 < 3s 视为重复） */
    if (s_fire.valid) {
        const float dx = x - s_fire_last_x;
        const float dy = y - s_fire_last_y;
        const float dist = sqrtf(dx * dx + dy * dy);
        const uint32_t dt_ms = (now - s_fire_last_time) * portTICK_PERIOD_MS;
        if (dist < 0.2f && dt_ms < 3000U) {
            return;
        }
    }

    s_fire.valid = true;
    s_fire.x_dm = x;
    s_fire.y_dm = y;
    s_fire_last_x = x;
    s_fire_last_y = y;
    s_fire_last_time = now;
    s_fire_seq++;

    ESP_LOGW(TAG, "火源坐标 (%.1f, %.1f) dm", (double)x, (double)y);
}

static void on_uav_state(int16_t p1, int16_t p2)
{
    const uint16_t u16 = (uint16_t)p2;      /* 先转 uint16_t，避免符号扩展 */
    const uint8_t mission = (uint8_t)(u16 & 0xFF);
    const uint8_t flags = (uint8_t)((u16 >> 8) & 0xFF);

    const bool changed = (!s_state.valid) || (s_state.state != (uint8_t)p1) ||
                         (s_state.mission_id != mission) || (s_state.flags != flags);

    s_state.valid = true;
    s_state.state = (uint8_t)p1;
    s_state.mission_id = mission;
    s_state.flags = flags;
    s_state.frames++;

    if (changed) {
        ESP_LOGI(TAG, "无人机状态 state=%d mission=%d flags=0x%02X",
                 s_state.state, mission, flags);
    }

    /* 起飞（或任务切换）时清零航程，协议 §4.2 */
    if (s_state.state == UAV_STATE_TAKEOFF) {
        track_reset();
        s_uav.valid = false;
    }
}

static bool type_allowed(uint8_t type)
{
    return type == FRAME_TYPE_UAV_POS || type == FRAME_TYPE_FIRE_POS ||
           type == FRAME_TYPE_UAV_STATE || type == FRAME_TYPE_MISSION_START;
}

static void handle_frame(const uint8_t *f)
{
    const uint8_t type = f[2];
    const int16_t p1 = (int16_t)((uint16_t)f[4] | ((uint16_t)f[5] << 8));
    const int16_t p2 = (int16_t)((uint16_t)f[6] | ((uint16_t)f[7] << 8));

    s_last_rx = xTaskGetTickCount();
    s_frames++;

    switch (type) {
    case FRAME_TYPE_UAV_POS:   on_uav_pos(p1, p2);   break;
    case FRAME_TYPE_FIRE_POS:  on_fire_pos(p1, p2);  break;
    case FRAME_TYPE_UAV_STATE: on_uav_state(p1, p2); break;
    default:                                          break;
    }
}

/* ========================================================================= */
/* 流解析（带防吞帧重同步）                                                  */
/* ========================================================================= */
static uint8_t s_ring[RX_RING_MAX];
static int     s_ring_len = 0;

static void ring_consume(int n)
{
    if (n >= s_ring_len) {
        s_ring_len = 0;
        return;
    }
    memmove(s_ring, s_ring + n, (size_t)(s_ring_len - n));
    s_ring_len -= n;
}

static void parser_feed(const uint8_t *data, int n)
{
    if (n <= 0) {
        return;
    }
    if (s_ring_len + n > RX_RING_MAX) {
        s_ring_len = 0;                 /* 溢出：整体丢弃重新同步 */
    }
    memcpy(s_ring + s_ring_len, data, (size_t)n);
    s_ring_len += n;

    while (s_ring_len >= 2) {
        /* 1) 找帧头 AA 55 */
        int head = -1;
        for (int i = 0; i + 1 < s_ring_len; i++) {
            if (s_ring[i] == 0xAA && s_ring[i + 1] == 0x55) {
                head = i;
                break;
            }
        }
        if (head < 0) {
            /* 没有帧头：只保留最后一个字节（防止 0xAA 被切在两次之间） */
            if (s_ring_len > 1) {
                ring_consume(s_ring_len - 1);
            }
            return;
        }
        if (head > 0) {
            ring_consume(head);
        }
        if (s_ring_len < FRAME_LEN) {
            return;                     /* 等更多字节 */
        }

        /* 2) 校验：帧尾 -> 类型 -> CRC */
        const uint8_t *f = s_ring;
        const uint16_t crc_calc = crc16_ccitt(f, 8);
        const uint16_t crc_recv = (uint16_t)((uint16_t)f[8] | ((uint16_t)f[9] << 8));

        if (f[10] == 0x0D && f[11] == 0x0A &&
            type_allowed(f[2]) && crc_calc == crc_recv) {
            handle_frame(f);
            ring_consume(FRAME_LEN);
        } else {
            /* 3) 防吞帧：只丢前 2 字节假帧头，再重新搜索 */
            s_errors++;
            ring_consume(2);
        }
    }
}

/* ========================================================================= */
/* 接收任务                                                                  */
/* ========================================================================= */
static void link_task(void *arg)
{
    (void)arg;
    uint8_t buf[128];

    for (;;) {
        const int n = uart_read_bytes(LINK_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(20));
        if (n > 0) {
            parser_feed(buf, n);
        }
    }
}

/* ========================================================================= */
/* 上行 0x10 MISSION_START                                                   */
/* ========================================================================= */
static uint8_t s_mission_sel = 2;       /* 默认发挥部分 */

void link_set_selected_mission(uint8_t id)
{
    if (id < 1 || id > 6) {
        return;
    }
    s_mission_sel = id;
}

uint8_t link_get_selected_mission(void)
{
    return s_mission_sel;
}

esp_err_t link_send_selected_mission(void)
{
    return link_send_mission_start(s_mission_sel);
}

esp_err_t link_send_mission_start(uint8_t mission_id)
{
    if (mission_id < 1 || mission_id > 6) {
        ESP_LOGW(TAG, "任务号 %d 越界（1..6）", mission_id);
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t f[FRAME_LEN];
    f[0] = 0xAA;
    f[1] = 0x55;
    f[2] = FRAME_TYPE_MISSION_START;
    f[3] = s_tx_seq++;
    f[4] = (uint8_t)(mission_id & 0xFF);
    f[5] = 0x00;
    f[6] = (uint8_t)(MISSION_START_MAGIC & 0xFF);
    f[7] = (uint8_t)((MISSION_START_MAGIC >> 8) & 0xFF);
    const uint16_t crc = crc16_ccitt(f, 8);
    f[8] = (uint8_t)(crc & 0xFF);
    f[9] = (uint8_t)((crc >> 8) & 0xFF);
    f[10] = 0x0D;
    f[11] = 0x0A;

    ESP_LOGW(TAG, "上行 MISSION_START：mission_id=%d，连发 3 帧", mission_id);

    /* 协议 §4.5：连发 3 帧相同 seq，间隔 50~100ms */
    for (int i = 0; i < 3; i++) {
        uart_write_bytes(LINK_UART_NUM, f, FRAME_LEN);
        vTaskDelay(pdMS_TO_TICKS(80));
    }

    track_reset();
    return ESP_OK;
}

/* ========================================================================= */
/* 初始化                                                                    */
/* ========================================================================= */
esp_err_t link_start(void)
{
    const uart_config_t cfg = {
        .baud_rate  = LINK_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    /* RX 2048 / TX 512：上行要发 0x10，TX 缓冲不能是 0（协议 §2.2） */
    esp_err_t err = uart_driver_install(LINK_UART_NUM, 2048, 512, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART 驱动安装失败：%s", esp_err_to_name(err));
        return err;
    }
    err = uart_param_config(LINK_UART_NUM, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART 参数配置失败：%s", esp_err_to_name(err));
        return err;
    }
    err = uart_set_pin(LINK_UART_NUM, LINK_PIN_TX, LINK_PIN_RX,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART 引脚映射失败：%s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "链路就绪：UART1 TX=IO%d RX=IO%d %d 8N1，超时 %d ms，协议 v4（12B 帧）",
             LINK_PIN_TX, LINK_PIN_RX, LINK_BAUD, LINK_TIMEOUT_MS);

    if (xTaskCreate(link_task, "link", 4096, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "链路接收任务创建失败");
        return ESP_FAIL;
    }
    return ESP_OK;
}

/* ========================================================================= */
/* 查询接口                                                                  */
/* ========================================================================= */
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
    if (!s_fire.valid) {
        return false;
    }
    if (out != NULL) {
        *out = s_fire;
    }
    return true;
}

void link_get_uav_pos(link_uav_pos_t *out)
{
    if (out != NULL) {
        *out = s_uav;
    }
}

void link_get_uav_state(link_uav_state_t *out)
{
    if (out != NULL) {
        *out = s_state;
    }
}

int link_get_track(float *xy_dm, int max_pts)
{
    if (xy_dm == NULL || max_pts <= 0) {
        return 0;
    }
    int n = s_track_count;
    if (n > max_pts) {
        n = max_pts;
    }
    /* 从最旧的点开始拷贝 */
    int idx = (s_track_head - s_track_count + LINK_TRACK_MAX) % LINK_TRACK_MAX;
    if (s_track_count > max_pts) {
        idx = (idx + (s_track_count - max_pts)) % LINK_TRACK_MAX;
    }
    for (int i = 0; i < n; i++) {
        xy_dm[2 * i] = s_track[idx][0];
        xy_dm[2 * i + 1] = s_track[idx][1];
        idx = (idx + 1) % LINK_TRACK_MAX;
    }
    return n;
}

bool link_is_alive(void)
{
    if (s_last_rx == 0) {
        return false;
    }
    const uint32_t dt = (xTaskGetTickCount() - s_last_rx) * portTICK_PERIOD_MS;
    return dt < LINK_TIMEOUT_MS;
}

uint32_t link_frame_count(void)
{
    return s_frames;
}

uint32_t link_error_count(void)
{
    return s_errors;
}
