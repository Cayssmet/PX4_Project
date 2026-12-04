/**
 * @file    odometry.h
 * @brief   里程计 —— 把编码器计数换算成「走了多远、转到哪个朝向」
 *
 * 差速小车的里程推算（dead reckoning）：
 *   左轮行程 dL = 左轮圈数 × π × 轮径
 *   右轮行程 dR = 右轮圈数 × π × 轮径
 *   车体位移   d  = (dL + dR) / 2
 *   航向变化   dθ = (dR - dL) / 轮距        （弧度，逆时针为正 = 左转）
 *
 * 注意这是**纯推算**，没有外部绝对参考，所以误差会随时间累积
 * （轮子打滑、轮径不准、轮距不准都会积进去）。
 * 短距离定位（几米内）精度完全够用；要长距离精确导航需要额外传感器。
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float left_mm;      /**< 左轮累计行程（mm，前进为正） */
    float right_mm;     /**< 右轮累计行程（mm） */
    float dist_mm;      /**< 车体中心累计前进距离（mm） */
    float heading_deg;  /**< 航向角（度，逆时针为正 = 左转） */
    float speed_mm_s;   /**< 当前前进速度（mm/s，由本周期增量算出） */
    float turn_dps;     /**< 当前角速度（度/秒，逆时针为正） */
} odometry_t;

/**
 * @brief  初始化里程计（清零）
 * @return ESP_OK               成功
 *         ESP_ERR_INVALID_STATE 编码器不可用（没有反馈就算不出里程）
 */
esp_err_t odometry_init(void);

/**
 * @brief  推进一次里程推算
 * @param  period_ms  距上次调用的时间（毫秒）
 *
 * 必须在编码器 encoder_update() **之后**、同一周期内调用。
 */
void odometry_update(uint32_t period_ms);

/**
 * @brief  读取当前里程（只读指针，不要修改）
 */
const odometry_t *odometry_get(void);

/**
 * @brief  只清零「位置」（航向 + 行程），不改编码器原始计数
 *
 * 位置环开始一条新指令前会调用它，让目标值相对当前位置计算。
 */
void odometry_reset_pose(void);

/** @brief 里程计是否可用（编码器是否就绪） */
bool odometry_is_ready(void);

#ifdef __cplusplus
}
#endif
