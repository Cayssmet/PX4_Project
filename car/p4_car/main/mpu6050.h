/**
 * @file    mpu6050.h
 * @brief   MPU6050 陀螺仪 —— 用 Z 轴角速度积分出航向角
 *
 * 【为什么要它】
 * 编码器测的是「轮子转了多少圈」，不是「车身转了多少度」。原地转向时轮子
 * 横向擦地必然打滑，编码器会把 75° 记成 90°，位置环据此停车，车就转不够。
 * 陀螺仪直接测车身角速度，不受打滑影响 —— 这是转向精度的根本解法。
 *
 * 【代价：零漂】
 * 角速度积分必然有累积漂移，所以上电时必须保持**静止**做零偏标定
 * （默认采 400 个样本，约 0.8 秒）。标定后残差约 0.01~0.05°/s，
 * 一次 90° 转向只花 1 秒，漂移可以忽略。
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 I2C 与 MPU6050，并做陀螺仪零偏标定
 *
 * ⚠ 调用后约 1 秒内**必须保持静止**，否则零偏标定不准、航向会持续漂移。
 *
 * @return ESP_OK            成功
 *         ESP_ERR_NOT_FOUND 读 WHO_AM_I 失败（接线/地址不对）
 *         其它              I2C 错误
 */
esp_err_t mpu6050_init(void);

/**
 * @brief 重新做一次零偏标定（**调用期间必须静止**）
 *
 * 什么时候需要重标：
 *   - 换了放置位置（车体倾斜/朝向变化）
 *   - 刚跑完电机，芯片发热导致零偏漂移
 *   - 观察到静止时航向仍持续漂移
 *
 * @return ESP_OK               标定成功
 *         ESP_ERR_INVALID_STATE 采样期间检测到车体在动（极差过大），未采用本次结果
 */
esp_err_t mpu6050_calibrate(void);

/** @brief 当前零偏（度/秒），用来判断标定质量，正常应 < 0.1°/s */
float mpu6050_get_bias_dps(void);

/** @brief 是否已初始化成功 */
bool mpu6050_is_ready(void);

/**
 * @brief 读一次陀螺仪并累积航向（由控制任务每周期调用）
 * @param dt_s 距上次调用经过的秒数
 *
 * 内部：读 GYRO_ZOUT，减去零偏，乘 dt 累加进航向角。
 */
void mpu6050_update(float dt_s);

/** @brief 当前航向角（度），**逆时针为正**，与 odometry 的航向约定一致 */
float mpu6050_get_yaw_deg(void);

/** @brief 当前 Z 轴角速度（度/秒），逆时针为正 */
float mpu6050_get_rate_dps(void);

/** @brief 航向清零（换指令、重新标定起点时调用） */
void mpu6050_reset_yaw(void);

#ifdef __cplusplus
}
#endif
