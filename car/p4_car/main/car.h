/**
 * @file    car.h
 * @brief   底盘运动层 —— 差速驱动小车的「动作」抽象
 *
 * 这一层负责把「前进 / 后退 / 左转 / 右转 / 原地旋转 / 停止」翻译成
 * 左右两个轮子的速度，调用 motor 层执行。
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 小车动作 */
typedef enum {
    CAR_STOP = 0,       /**< 停止 */
    CAR_FORWARD,        /**< 前进 */
    CAR_BACKWARD,       /**< 后退 */
    CAR_LEFT,           /**< 差速左转（左轮慢/右轮快，边走边转） */
    CAR_RIGHT,          /**< 差速右转（左轮快/右轮慢） */
    CAR_SPIN_LEFT,      /**< 原地左转（左轮后退、右轮前进） */
    CAR_SPIN_RIGHT,     /**< 原地右转（左轮前进、右轮后退） */
} car_dir_t;

/**
 * @brief  初始化底盘（内部会调用 motor_init）
 * @return ESP_OK 成功；其它为底层错误码
 */
esp_err_t car_init(void);

/**
 * @brief  直接指定左右轮速度（最底层接口，高级动作用它实现）
 * @param  left_pct   左轮速度 -100 ~ +100
 * @param  right_pct  右轮速度 -100 ~ +100
 */
void car_set_wheel_speed(int left_pct, int right_pct);

/**
 * @brief  直接指定左右轮**占空比**（闭环调速专用，绕过死区映射）
 * @param  left_duty   左轮占空比 -100 ~ +100
 * @param  right_duty  右轮占空比 -100 ~ +100
 *
 * 速度环 PI 算出的输出走这个口子（motor_set_speed 会再做一次死区重映射，
 * 而 PI 输出本身就是占空比，不能再被重映射一次）。
 * 直线修正 car_set_trim() 仍然生效。
 */
void car_set_wheel_output(int left_duty, int right_duty);

/**
 * @brief  执行一个动作
 * @param  dir       动作方向
 * @param  speed_pct 速度 0 ~ 100；传 0 则使用 car_board.h 里的默认速度
 */
void car_move(car_dir_t dir, int speed_pct);

/**
 * @brief  停止（滑行）
 */
void car_stop(void);

/**
 * @brief  刹车停止（立刻停住）
 */
void car_brake(void);

/**
 * @brief  把「动作」翻译成左右轮速度，但【不驱动电机】
 * @param  dir        动作
 * @param  speed_pct  速度 0~100；传 0 或负数表示使用默认速度
 * @param  left_pct   输出：左轮速度 -100 ~ +100
 * @param  right_pct  输出：右轮速度 -100 ~ +100
 *
 * car_move() 和底盘控制任务（car_task.c）都调用它，
 * 保证「动作 → 轮速」的语义在整个工程里只有一份实现。
 */
void car_dir_to_wheel_speeds(car_dir_t dir, int speed_pct, int *left_pct, int *right_pct);

/**
 * @brief  读取当前动作（线程安全）
 *
 * 数据源是 car.c 内部的 s_dir。底盘控制任务每周期会调用
 * car_set_current_dir() 写入，因此队列架构下本函数也能拿到真实动作。
 */
car_dir_t car_get_dir(void);

/**
 * @brief  写入当前动作（供底盘控制任务使用，应用代码不要调用）
 *
 * 存在的意义：让「当前动作」在工程里只有 car.c 一个数据源，
 * 避免 car_get_dir() 与 car_task_get_current_dir() 各持一份状态互相矛盾。
 */
void car_set_current_dir(car_dir_t dir);

/**
 * @brief  直线修正：补偿两个电机/轮子之间的个体差异
 * @param  left_trim_pct   左轮修正百分比，正数加快、负数减慢（-30 ~ +30）
 * @param  right_trim_pct  右轮修正百分比
 *
 * 用法：如果小车直行时总往右偏，说明左轮偏慢，就调大左轮 trim。
 */
void car_set_trim(int left_trim_pct, int right_trim_pct);

#ifdef __cplusplus
}
#endif
