/**
 * @file    motor.h
 * @brief   电机驱动层 —— 把 H 桥驱动板（AT8236）抽象成「速度 -100 ~ +100」
 *
 * 这一层只关心「某一个轮子转多快、往哪个方向转」，不关心左右轮怎么配合。
 * 左右轮配合的逻辑在 car.h / car.c 里。
 *
 * AT8236 每路电机是两根 PWM 输入（IN1/IN2），所以这里走 car_board.h 的
 * CAR_DRIVER_DUAL_PWM 模式；对外接口与以前用 TB6612 时完全一致。
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 电机编号 */
typedef enum {
    MOTOR_LEFT  = 0,    /**< 左轮（A 通道） */
    MOTOR_RIGHT = 1,    /**< 右轮（B 通道） */
    MOTOR_COUNT,        /**< 电机数量，仅用于数组长度 */
} motor_id_t;

/**
 * @brief  初始化电机层（配置 GPIO 与 LEDC PWM）
 * @return ESP_OK               初始化成功
 *         ESP_ERR_INVALID_STATE 引脚尚未在 car_board.h 中配置
 */
esp_err_t motor_init(void);

/**
 * @brief  设置电机速度
 * @param  id     电机编号
 * @param  speed  速度，范围 -100 ~ +100
 *                正数前进、负数后退、0 为滑行停止（coast）
 */
void motor_set_speed(motor_id_t id, int speed);

/**
 * @brief  直接按占空比输出（闭环调速用，**绕过死区映射**）
 * @param  id        电机编号
 * @param  duty_pct  占空比百分比 -100 ~ +100
 *
 * 与 motor_set_speed() 的区别：本函数不做「速度 → 死区重映射」，
 * 给多少占空比就输出多少。速度环 PI 算出的修正量必须走这个口子。
 * 方向取反（CAR_*_MOTOR_INVERT）仍然生效。
 */
void motor_set_output(motor_id_t id, int duty_pct);

/**
 * @brief  读取该电机最近一次实际输出的占空比
 * @return -100 ~ +100
 */
int motor_get_output(motor_id_t id);

/**
 * @brief  把请求速度映射成占空比百分比（开环用，含启动死区补偿）
 * @param  speed_pct  -100 ~ +100
 * @return -100 ~ +100 的占空比百分比
 */
int motor_speed_to_duty_pct(int speed_pct);

/**
 * @brief  速度环前馈：目标转速(RPM) -> 占空比
 * @param  rpm  目标输出轴转速，可正可负
 * @return -100 ~ +100
 *
 * 公式：duty = 死区 + (100 - 死区) × |rpm| / 满速
 *
 * 为什么必须做死区补偿：实测这台电机给到 49.7% 占空比才开始转，
 * 如果前馈只给 rpm/满速×100（纯线性），低速段会差出 20~30 个百分点，
 * 全靠 PI 积分去补 —— 结果就是「减速后要好几秒才收敛」。
 *
 * rpm 接近 0 时直接返回 0（否则死区补偿会让停车变成 50% 占空比）。
 */
int motor_rpm_to_duty_pct(float rpm);

/**
 * @brief  让驱动进入「滑行 + 低功耗」状态（AT8236 没有 STBY 脚，用两路拉低代替）
 * @param  enable  true  = 两路输入拉低，输出高阻，约 1ms 后芯片自动进休眠；
 *                         false = 不需要动作（下一次输出会重新驱动两路）
 *
 * 注意：本函数会**取消刹车**（刹车要求两路同时为高），所以急停流程不要调它 ——
 * 急停要的是「立刻停住并保持」，应该用 motor_brake() / car_brake()。
 */
void motor_standby(bool enable);

/**
 * @brief  读取该电机最近一次设定的速度
 * @param  id  电机编号
 * @return -100 ~ +100
 */
int motor_get_speed(motor_id_t id);

/**
 * @brief  刹车：把电机两端短接，立刻停住（比滑行停得快）
 * @param  id  电机编号
 */
void motor_brake(motor_id_t id);

/** @brief 两个电机都滑行停止 */
void motor_coast_all(void);

/** @brief 两个电机都刹车 */
void motor_brake_all(void);

/**
 * @brief  电机引脚是否已在 car_board.h 中配置完整
 * @return true 已配置；false 未配置（此时不会驱动任何引脚）
 */
bool motor_is_configured(void);

#ifdef __cplusplus
}
#endif
