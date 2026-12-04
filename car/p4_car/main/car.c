/**
 * @file    car.c
 * @brief   底盘运动层实现（差速驱动）+ 电机输出的互斥保护
 *
 * 差速小车原理：两个轮子转速不同就会转弯。
 *   前进      左轮 +  右轮 +
 *   后退      左轮 -  右轮 -
 *   差速左转  左轮慢  右轮快
 *   原地左转  左轮 -  右轮 +   （两轮反向，绕中心自转）
 *
 * 【并发说明】
 * car_set_wheel_speed() 是「唯一写电机」的收口点，内部用互斥锁保护。
 * 底盘控制任务（car_task.c）每个周期也只从这一个口子输出，所以即使其他
 * 任务直接调用 car_move() 调试，也不会和控制任务抢电机。
 * 注意：持锁期间绝不调用会再次加锁的函数（互斥锁不可重入，否则死锁）。
 */
#include "car.h"
#include "car_board.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"

static const char *TAG = "car";

static car_dir_t         s_dir    = CAR_STOP;
static int               s_trim_l = 0;   /* 左轮修正百分比 */
static int               s_trim_r = 0;   /* 右轮修正百分比 */
static SemaphoreHandle_t s_lock   = NULL;

/* ------------------------------------------------------------------------ */

static int clamp_pct(int v, int lo, int hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/** 施加直线修正：trim 为正则把该轮速度按比例调快 */
static int apply_trim(int speed, int trim)
{
    if (trim == 0 || speed == 0) {
        return speed;
    }
    return clamp_pct(speed + (speed * trim) / 100, -100, 100);
}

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

/* ------------------------------------------------------------------------ */
/* 对外接口                                                                  */
/* ------------------------------------------------------------------------ */

esp_err_t car_init(void)
{
    esp_err_t err = motor_init();
    if (err != ESP_OK) {
        return err;
    }

    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
        if (s_lock == NULL) {
            ESP_LOGE(TAG, "创建互斥锁失败");
            return ESP_ERR_NO_MEM;
        }
    }

    ESP_LOGI(TAG, "底盘初始化完成（差速驱动）");
    return ESP_OK;
}

void car_dir_to_wheel_speeds(car_dir_t dir, int speed_pct, int *left_pct, int *right_pct)
{
    if (left_pct == NULL || right_pct == NULL) {
        return;
    }

    /* speed_pct 传 0 表示用默认速度 */
    int sp    = (speed_pct <= 0) ? CAR_DEFAULT_SPEED_PCT : clamp_pct(speed_pct, 1, 100);
    int inner = (sp * CAR_TURN_SPEED_PCT) / 100;               /* 转弯时内侧轮 */
    int spin  = (speed_pct <= 0) ? CAR_SPIN_SPEED_PCT : sp;    /* 原地旋转速度 */

    switch (dir) {
    case CAR_FORWARD:    *left_pct =  sp;    *right_pct =  sp;    break;
    case CAR_BACKWARD:   *left_pct = -sp;    *right_pct = -sp;    break;
    case CAR_LEFT:       *left_pct =  inner; *right_pct =  sp;    break;
    case CAR_RIGHT:      *left_pct =  sp;    *right_pct =  inner; break;
    case CAR_SPIN_LEFT:  *left_pct = -spin;  *right_pct =  spin;  break;
    case CAR_SPIN_RIGHT: *left_pct =  spin;  *right_pct = -spin;  break;
    case CAR_STOP:
    default:             *left_pct =  0;     *right_pct =  0;     break;
    }
}

void car_set_wheel_speed(int left_pct, int right_pct)
{
    left_pct  = clamp_pct(left_pct,  -100, 100);
    right_pct = clamp_pct(right_pct, -100, 100);

    lock();
    motor_set_speed(MOTOR_LEFT,  apply_trim(left_pct,  s_trim_l));
    motor_set_speed(MOTOR_RIGHT, apply_trim(right_pct, s_trim_r));
    unlock();
}

void car_set_current_dir(car_dir_t dir)
{
    lock();
    s_dir = dir;
    unlock();
}

void car_set_wheel_output(int left_duty, int right_duty)
{
    left_duty  = clamp_pct(left_duty,  -100, 100);
    right_duty = clamp_pct(right_duty, -100, 100);

    lock();
    motor_set_output(MOTOR_LEFT,  apply_trim(left_duty,  s_trim_l));
    motor_set_output(MOTOR_RIGHT, apply_trim(right_duty, s_trim_r));
    unlock();
}

void car_move(car_dir_t dir, int speed_pct)
{
    if (dir < CAR_STOP || dir > CAR_SPIN_RIGHT) {
        dir = CAR_STOP;
    }

    int l = 0;
    int r = 0;

    car_dir_to_wheel_speeds(dir, speed_pct, &l, &r);
    car_set_wheel_speed(l, r);   /* 内部已加锁，这里不能再套一层 */

    car_set_current_dir(dir);
}

void car_stop(void)
{
    car_set_wheel_speed(0, 0);
    car_set_current_dir(CAR_STOP);
}

void car_brake(void)
{
    lock();
    motor_brake_all();
    unlock();

    car_set_current_dir(CAR_STOP);
}

car_dir_t car_get_dir(void)
{
    car_dir_t d;

    lock();
    d = s_dir;
    unlock();

    return d;
}

void car_set_trim(int left_trim_pct, int right_trim_pct)
{
    int l = clamp_pct(left_trim_pct,  -30, 30);
    int r = clamp_pct(right_trim_pct, -30, 30);

    lock();
    s_trim_l = l;
    s_trim_r = r;
    unlock();

    ESP_LOGI(TAG, "直线修正已设置：左 %d%% / 右 %d%%", l, r);
}
