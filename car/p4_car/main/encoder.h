/**
 * @file    encoder.h
 * @brief   两路正交编码器读出层（PCNT 硬件解码）—— MG310P20 GMR 编码器
 *
 * 用 ESP32-P4 的 PCNT（脉冲计数）外设做**硬件四倍频正交解码**，不占 CPU：
 *   A 相接 edge 信号、B 相接 level 信号；再用 B 相做 edge、A 相做 level，
 *   两个通道配合即可同时得到「走了多少」和「往哪个方向」。
 *
 * 计数换算（本工程实际配置）：
 *   输出轴一圈计数 = 500 × 20 × 4 = 40000 counts/圈
 *   20ms 采样下 1 个计数 ≈ 0.075 RPM —— 分辨率足够低速闭环。
 *   代价是约 0.75 圈就撞一次 ±30000 计数边界，所以依赖 PCNT 的 accum_count
 *   做硬件累加，并在软件侧加了「增量合理性检查」防回绕尖峰。
 *
 * ⚠ 接线安全：编码器供电已确定为 3.3V（接板子 3.3V 输出脚），
 *   A/B 输出摆幅即 3.3V，可直接接 P4 的 GPIO，无需电平转换。
 *   若将来改成 5V 供电，A/B 必须加电平转换，否则会打坏 P4 的 3.3V IO。
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ENCODER_LEFT  = 0,
    ENCODER_RIGHT = 1,
    ENCODER_COUNT
} encoder_id_t;

/**
 * @brief  初始化两路编码器（PCNT）
 * @return ESP_OK               成功
 *         ESP_ERR_INVALID_STATE 引脚未配置（car_board.h 里还是 GPIO_NUM_NC）
 */
esp_err_t encoder_init(void);

/**
 * @brief  采样一次：刷新增量计数与转速
 * @param  period_ms  距上次调用经过的时间（毫秒），必须 > 0
 *
 * 必须在固定周期内调用（推荐由底盘控制任务每 CAR_CONTROL_PERIOD_MS 调一次），
 * 否则算出的 RPM 不准。
 */
void encoder_update(uint32_t period_ms);

/** @brief 累计计数（有符号，正为前进方向）。用于里程/位置。 */
int encoder_get_count(encoder_id_t id);

/** @brief 上一个采样周期内的增量计数（有符号） */
int encoder_get_delta(encoder_id_t id);

/** @brief 输出轴转速（RPM，有符号；正为前进方向） */
float encoder_get_rpm(encoder_id_t id);

/** @brief 输出轴累计转数（圈，有符号） */
float encoder_get_turns(encoder_id_t id);

/** @brief 清零两路累计计数 */
void encoder_reset(void);

/** @brief 编码器引脚是否已在 car_board.h 中配置完整 */
bool encoder_is_configured(void);

/**
 * @brief  输出轴一圈的计数（线数 × 减速比 × 倍频）
 *
 * 里程/位置换算要用它：每毫米计数 = encoder_counts_per_rev() / (π × 轮径)。
 */
float encoder_counts_per_rev(void);

#ifdef __cplusplus
}
#endif
