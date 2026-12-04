/**
 * @file    pid.h
 * @brief   极简 PI 控制器（带积分限幅抗饱和）
 *
 * 只做一件事：把「目标值 - 实际值」变成控制输出。
 * 本工程用它做轮速闭环，也可以拿去控舵机、控温等。
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float kp;            /**< 比例增益 */
    float ki;            /**< 积分增益 */
    float integral;      /**< 积分累计值（内部状态） */
    float integral_max;  /**< 积分限幅，抗积分饱和 */
    float out_min;       /**< 输出下限 */
    float out_max;       /**< 输出上限 */
    bool  enabled;       /**< 关闭时 update 直接返回 0 */
} pi_ctrl_t;

/** @brief 复位控制器（清零积分）。换向、停车、切换模式时调用。 */
void pi_reset(pi_ctrl_t *c);

/**
 * @brief  执行一次 PI 运算
 * @param  c       控制器
 * @param  target  目标值
 * @param  actual  实际值
 * @param  dt_s    距上次调用的时间（秒），必须 > 0
 * @return 控制输出，已钳位到 out_min ~ out_max
 */
float pi_update(pi_ctrl_t *c, float target, float actual, float dt_s);

#ifdef __cplusplus
}
#endif
