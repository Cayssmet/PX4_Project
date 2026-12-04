/**
 * @file    motor.c
 * @brief   电机驱动层 —— 电子硬件到「-100 ~ +100 速度」的翻译
 *
 * 【本文件的写法】刻意保持扁平：两个轮子的引脚、通道、方向、状态全部是并列数组，
 * 下标 0 = 左轮、1 = 右轮。没有嵌套结构体，想看哪个轮子就看数组的哪一列。
 *
 * 【AT8236 是怎么被驱动的】
 *   AT8236 每路电机有两根输入 IN1/IN2，两根都是 PWM 输入：
 *     IN1 = 占空比, IN2 = 0   -> 正转
 *     IN1 = 0,     IN2 = 占空比 -> 反转
 *     IN1 = IN2 = 0          -> 滑行（约 1ms 后芯片自动进休眠）
 *     IN1 = IN2 = 1          -> 刹车（电机两端短接）
 *   所以「调速」不靠单独的 PWM 脚，直接给 IN1/IN2 占空比就行。
 */
#include "motor.h"
#include "car_board.h"

#include <stdlib.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "motor";

/* ------------------------------------------------------------------------ */
/* 所有硬件信息集中在这几张并列的数组里                                       */
/* 下标 0 = 左轮，下标 1 = 右轮                                              */
/* ------------------------------------------------------------------------ */

static const gpio_num_t s_in1[2] = { CAR_L_IN1, CAR_R_IN1 };
static const gpio_num_t s_in2[2] = { CAR_L_IN2, CAR_R_IN2 };

static const ledc_channel_t s_ch1[2] = { LEDC_CHANNEL_0, LEDC_CHANNEL_2 };
static const ledc_channel_t s_ch2[2] = { LEDC_CHANNEL_1, LEDC_CHANNEL_3 };

/* 方向取反开关（左右电机镜像安装时用），见 car_board.h 第 3 节 */
static const int s_invert[2] = { CAR_L_MOTOR_INVERT, CAR_R_MOTOR_INVERT };

/* 运行状态：用户请求的速度、实际输出的占空比（都是 -100 ~ +100） */
static int  s_speed[2] = { 0, 0 };
static int  s_duty[2]  = { 0, 0 };
static bool s_ready    = false;

/* ------------------------------------------------------------------------ */
/* 小工具                                                                    */
/* ------------------------------------------------------------------------ */

static inline bool pin_ok(gpio_num_t p)
{
    return ((int)p >= 0);
}

/** 写一档占空比（0 ~ CAR_PWM_MAX_DUTY） */
static inline void write_duty(ledc_channel_t ch, uint32_t duty)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

/** 百分比 -> LEDC 计数值 */
static inline uint32_t pct_to_count(int pct)
{
    if (pct <= 0) {
        return 0;
    }
    if (pct > 100) {
        pct = 100;
    }
    return ((uint32_t)pct * (uint32_t)CAR_PWM_MAX_DUTY) / 100U;
}

/* ------------------------------------------------------------------------ */
/* 对外：速度 <-> 占空比                                                     */
/* ------------------------------------------------------------------------ */

int motor_speed_to_duty_pct(int speed_pct)
{
    const int sign = (speed_pct < 0) ? -1 : 1;
    int       mag  = abs(speed_pct);

    if (mag == 0) {
        return 0;
    }
    if (mag > 100) {
        mag = 100;
    }

    /* 把 [1,100] 线性映射到 [死区,100]。
     * 用线性映射而不是「低于死区一律抬到死区」，否则速度斜坡在低速段会失效：
     * 1%~50% 全部变成同一个占空比，起步前几个周期占空比一模一样。 */
    const int span = 100 - CAR_SPEED_DEADZONE_PCT;
    const int duty = CAR_SPEED_DEADZONE_PCT + (mag * span) / 100;

    return sign * ((duty > 100) ? 100 : duty);
}

int motor_rpm_to_duty_pct(float rpm)
{
    const float dz  = (float)CAR_SPEED_DEADZONE_PCT;
    const float mag = (rpm < 0.0f) ? -rpm : rpm;

    /* 目标转速≈0 时不能套死区公式，否则「停车」会变成 50% 占空比 */
    if (mag < 0.5f || CAR_MAX_WHEEL_RPM <= 0.0f) {
        return 0;
    }

    /* duty = 死区 + (100-死区) × rpm/满速
     * 实测 80rpm -> 55.6%，150rpm -> 60.4%，与实测需要的 55.3% / 60.2% 基本吻合 */
    float pct = dz + (mag / CAR_MAX_WHEEL_RPM) * (100.0f - dz);

    if (pct > 100.0f) {
        pct = 100.0f;
    }
    return (int)((rpm < 0.0f) ? -pct : pct);
}

/* ------------------------------------------------------------------------ */
/* 初始化                                                                    */
/* ------------------------------------------------------------------------ */

bool motor_is_configured(void)
{
    for (int i = 0; i < 2; i++) {
        if (!pin_ok(s_in1[i]) || !pin_ok(s_in2[i])) {
            return false;
        }
    }
    return true;
}

static esp_err_t ledc_setup(void)
{
    const ledc_timer_config_t timer = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = CAR_PWM_RESOLUTION,
        .timer_num       = CAR_LEDC_TIMER,
        .freq_hz         = CAR_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };

    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LEDC 定时器配置失败: %s", esp_err_to_name(err));
        return err;
    }

    for (int i = 0; i < 2; i++) {
        for (int k = 0; k < 2; k++) {
            const ledc_channel_config_t cfg = {
                .gpio_num   = (k == 0) ? s_in1[i] : s_in2[i],
                .speed_mode = LEDC_LOW_SPEED_MODE,
                .channel    = (k == 0) ? s_ch1[i] : s_ch2[i],
                .intr_type  = LEDC_INTR_DISABLE,
                .timer_sel  = CAR_LEDC_TIMER,
                .duty       = 0,
                .hpoint     = 0,
            };

            err = ledc_channel_config(&cfg);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "LEDC 通道配置失败(%s IN%d): %s",
                         (i == 0) ? "左轮" : "右轮", k + 1, esp_err_to_name(err));
                return err;
            }
        }
    }
    return ESP_OK;
}

esp_err_t motor_init(void)
{
    if (s_ready) {
        return ESP_OK;
    }

    if (!motor_is_configured()) {
        ESP_LOGW(TAG, "电机引脚没配置，跳过初始化（不驱动任何引脚）");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = ledc_setup();
    if (err != ESP_OK) {
        return err;
    }

    /* 模块上如果有一根 EN/STBY，必须拉高芯片才出力 */
#if CAR_DRIVER_ENABLE_USED
    if (pin_ok(CAR_DRIVER_ENABLE_PIN)) {
        const gpio_config_t io = {
            .pin_bit_mask = (1ULL << (int)CAR_DRIVER_ENABLE_PIN),
            .mode         = GPIO_MODE_OUTPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_DISABLE,
        };
        err = gpio_config(&io);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "驱动使能脚配置失败: %s", esp_err_to_name(err));
            return err;
        }
        gpio_set_level(CAR_DRIVER_ENABLE_PIN, 1);
        ESP_LOGI(TAG, "驱动使能脚 GPIO%d 已拉高", (int)CAR_DRIVER_ENABLE_PIN);
    }
#endif

    s_ready = true;
    ESP_LOGI(TAG, "电机层就绪：双 PWM / %d Hz / %d bit / 左 %d,%d 右 %d,%d",
             CAR_PWM_FREQ_HZ, (int)CAR_PWM_RESOLUTION,
             (int)s_in1[0], (int)s_in2[0], (int)s_in1[1], (int)s_in2[1]);
    return ESP_OK;
}

/* ------------------------------------------------------------------------ */
/* 输出                                                                      */
/* ------------------------------------------------------------------------ */

void motor_set_output(motor_id_t id, int duty_pct)
{
    if (id < 0 || id >= MOTOR_COUNT) {
        return;
    }

    if (duty_pct > 100)  duty_pct = 100;
    if (duty_pct < -100) duty_pct = -100;

    s_duty[id] = duty_pct;

    if (!s_ready) {
        return;
    }

    const int out = s_invert[id] ? -duty_pct : duty_pct;

    if (out == 0) {
        /* 滑行：两根都拉低。AT8236 保持约 1ms 后自动休眠，省电。 */
        write_duty(s_ch1[id], 0);
        write_duty(s_ch2[id], 0);
        return;
    }

    /* 正转：IN1 出 PWM、IN2 拉低；反转反过来。
     * 先写要变低的那一路，换向时会经过一个"两路都低"的瞬间，
     * 不会出现 IN1=IN2=1 的刹车冲击。 */
    const uint32_t duty = pct_to_count(abs(out));

    if (out > 0) {
        write_duty(s_ch2[id], 0);
        write_duty(s_ch1[id], duty);
    } else {
        write_duty(s_ch1[id], 0);
        write_duty(s_ch2[id], duty);
    }
}

void motor_set_speed(motor_id_t id, int speed)
{
    if (id < 0 || id >= MOTOR_COUNT) {
        return;
    }

    if (speed > 100)  speed = 100;
    if (speed < -100) speed = -100;

    s_speed[id] = speed;
    motor_set_output(id, motor_speed_to_duty_pct(speed));
}

void motor_brake(motor_id_t id)
{
    if (id < 0 || id >= MOTOR_COUNT) {
        return;
    }

    s_speed[id] = 0;

    if (!s_ready) {
        return;
    }

    /* 刹车：两根同时拉高 = 电机两端短接 */
    write_duty(s_ch1[id], CAR_PWM_MAX_DUTY);
    write_duty(s_ch2[id], CAR_PWM_MAX_DUTY);
}

void motor_standby(bool enable)
{
    /* AT8236 没有 STBY 脚，这里用「两路拉低 = 滑行 + 休眠」代替。
     * 注意它会取消刹车，所以急停不要调它。 */
    if (!enable) {
        return;
    }

    for (int i = 0; i < 2; i++) {
        s_speed[i] = 0;
        s_duty[i]  = 0;
        if (s_ready) {
            write_duty(s_ch1[i], 0);
            write_duty(s_ch2[i], 0);
        }
    }
}

/* ------------------------------------------------------------------------ */
/* 读回                                                                      */
/* ------------------------------------------------------------------------ */

int motor_get_output(motor_id_t id)
{
    return (id < 0 || id >= MOTOR_COUNT) ? 0 : s_duty[id];
}

int motor_get_speed(motor_id_t id)
{
    return (id < 0 || id >= MOTOR_COUNT) ? 0 : s_speed[id];
}

void motor_coast_all(void)
{
    motor_set_speed(MOTOR_LEFT, 0);
    motor_set_speed(MOTOR_RIGHT, 0);
}

void motor_brake_all(void)
{
    motor_brake(MOTOR_LEFT);
    motor_brake(MOTOR_RIGHT);
}
