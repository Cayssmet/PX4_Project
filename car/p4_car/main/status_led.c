/**
 * @file    status_led.c
 * @brief   板载 WS2812 状态灯实现
 *
 * 用一个后台任务处理闪烁，调用者 set 完就走，不会阻塞主逻辑。
 * 状态变量由一把短锁保护，避免出现「新状态 + 旧颜色」这类撕裂读
 * （最坏只会闪一下，加锁后连这一下也没有了）。
 */
#include "status_led.h"
#include "car_board.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "led_strip.h"

static const char *TAG = "status_led";

/* 颜色（满值）+ 闪烁节奏。off_ms == 0 表示常亮。 */
typedef struct {
    uint8_t  r, g, b;
    uint16_t on_ms;
    uint16_t off_ms;
} led_pattern_t;

static const led_pattern_t s_patterns[] = {
    [LED_STATE_OFF]          = {   0,   0,   0,    0,    0 },
    [LED_STATE_IDLE]         = {   0,   0, 255, 1000,    0 },  /* 蓝常亮 */
    [LED_STATE_RUNNING]      = {   0, 255,   0, 1000,    0 },  /* 绿常亮 */
    [LED_STATE_STOPPED]      = { 255,   0,   0, 1000,    0 },  /* 红常亮 */
    [LED_STATE_ERROR]        = { 255,   0,   0,  120,  120 },  /* 红快闪 */
    [LED_STATE_UNCONFIGURED] = { 255, 180,   0,  800,  800 },  /* 黄慢闪 */
};

static led_strip_handle_t s_strip  = NULL;
static SemaphoreHandle_t  s_lock   = NULL;
static bool               s_inited = false;

/* 以下状态受 s_lock 保护 */
static status_led_state_t s_state    = LED_STATE_OFF;
static bool               s_manual   = false;
static uint8_t            s_manual_r = 0;
static uint8_t            s_manual_g = 0;
static uint8_t            s_manual_b = 0;

/* ------------------------------------------------------------------------ */

static inline void lock(void)
{
    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
}

static inline void unlock(void)
{
    if (s_lock) {
        xSemaphoreGive(s_lock);
    }
}

/** 按 BOARD_LED_BRIGHTNESS 缩放亮度 */
static uint8_t scale(uint8_t v)
{
    return (uint8_t)(((uint32_t)v * (uint32_t)BOARD_LED_BRIGHTNESS) / 255U);
}

static void apply(uint8_t r, uint8_t g, uint8_t b)
{
    if (s_strip == NULL) {
        return;                 /* init 失败时被调用也是安全的 */
    }
    led_strip_set_pixel(s_strip, 0, scale(r), scale(g), scale(b));
    led_strip_refresh(s_strip);
}

static void led_task(void *arg)
{
    bool on = true;

    while (1) {
        /* 一次性取走状态快照，避免读到「新 manual 标志 + 旧颜色」这种组合 */
        lock();
        const bool               manual = s_manual;
        const uint8_t            mr     = s_manual_r;
        const uint8_t            mg     = s_manual_g;
        const uint8_t            mb     = s_manual_b;
        const status_led_state_t st     = s_state;
        unlock();

        if (manual) {
            apply(mr, mg, mb);
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        const led_pattern_t *p = &s_patterns[st];

        if (p->on_ms == 0 && p->off_ms == 0) {
            /* 熄灭 */
            apply(0, 0, 0);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (p->off_ms == 0) {
            /* 常亮 */
            apply(p->r, p->g, p->b);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (on) {
            apply(p->r, p->g, p->b);
            vTaskDelay(pdMS_TO_TICKS(p->on_ms));
        } else {
            apply(0, 0, 0);
            vTaskDelay(pdMS_TO_TICKS(p->off_ms));
        }
        on = !on;
    }
}

/* ------------------------------------------------------------------------ */
/* 对外接口                                                                  */
/* ------------------------------------------------------------------------ */

esp_err_t status_led_init(void)
{
    if (s_inited) {
        return ESP_OK;
    }

    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        ESP_LOGE(TAG, "创建状态灯互斥锁失败");
        return ESP_ERR_NO_MEM;
    }

    led_strip_config_t strip_cfg = {
        .strip_gpio_num   = BOARD_LED_GPIO,
        .max_leds         = BOARD_LED_COUNT,
        /* 显式指定，不要依赖「枚举第 0 项恰好是 GRB」——
         * 组件将来若调整枚举顺序，WS2812 会静默变成错误的颜色顺序。 */
        .led_pixel_format = LED_PIXEL_FORMAT_GRB,
        .led_model        = LED_MODEL_WS2812,
    };

    led_strip_rmt_config_t rmt_cfg = {
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .resolution_hz     = 10 * 1000 * 1000,
        .mem_block_symbols = 64,
    };

    esp_err_t err = led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &s_strip);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "WS2812 初始化失败: %s", esp_err_to_name(err));
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
        return err;
    }

    led_strip_set_pixel(s_strip, 0, 0, 0, 0);
    led_strip_refresh(s_strip);

    if (xTaskCreate(led_task, "status_led", BOARD_LED_TASK_STACK, NULL,
                    BOARD_LED_TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "创建状态灯任务失败");
        return ESP_ERR_NO_MEM;
    }

    s_inited = true;
    ESP_LOGI(TAG, "状态灯初始化完成（GPIO %d）", (int)BOARD_LED_GPIO);
    return ESP_OK;
}

void status_led_set_state(status_led_state_t state)
{
    if (state < LED_STATE_OFF || state > LED_STATE_UNCONFIGURED) {
        return;
    }

    lock();
    s_manual = false;
    s_state  = state;
    unlock();
}

void status_led_set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    lock();
    s_manual_r = r;
    s_manual_g = g;
    s_manual_b = b;
    s_manual   = true;
    unlock();
}
