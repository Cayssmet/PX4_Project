/**
 * @file    status_led.h
 * @brief   板载 WS2812 状态灯 —— 用颜色直观显示小车当前状态
 *
 * 内部自带一个 FreeRTOS 任务负责闪烁，调用者只需要 set 状态，不阻塞。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 状态灯语义 */
typedef enum {
    LED_STATE_OFF = 0,      /**< 熄灭 */
    LED_STATE_IDLE,         /**< 蓝色常亮：待机 */
    LED_STATE_RUNNING,      /**< 绿色常亮：运行中 */
    LED_STATE_STOPPED,      /**< 红色常亮：停止 */
    LED_STATE_ERROR,        /**< 红色快闪：出错 */
    LED_STATE_UNCONFIGURED, /**< 黄色慢闪：引脚未配置，等待填写 car_board.h */
} status_led_state_t;

/**
 * @brief  初始化状态灯（会创建后台闪烁任务）
 * @return ESP_OK 成功
 */
esp_err_t status_led_init(void);

/**
 * @brief  切换状态灯语义
 * @param  state  目标状态
 */
void status_led_set_state(status_led_state_t state);

/**
 * @brief  直接指定颜色（会覆盖当前语义状态，直到下次 set_state）
 * @param  r/g/b  0 ~ 255
 */
void status_led_set_rgb(uint8_t r, uint8_t g, uint8_t b);

#ifdef __cplusplus
}
#endif
