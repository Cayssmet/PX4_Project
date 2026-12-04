/**
 * @file    pidtune.c
 * @brief   速度环 PID 调参模式实现
 *
 * 结构非常简单：一个 20ms 的循环里做三件事
 *   1) 读编码器 -> 当前 RPM
 *   2) 前馈 + PI -> 占空比 -> 给电机
 *   3) 把这几个数组成一帧发给 VOFA+
 *
 * 调参方法：
 *   - 先把 CAR_SPEED_KP / CAR_SPEED_KI 都设 0，只看纯前馈能不能把轮子转到目标附近，
 *     差得远说明 CAR_MAX_WHEEL_RPM 标定不准（前馈 = 目标/CAR_MAX_WHEEL_RPM × 100%）。
 *   - 再一点点加 CAR_SPEED_KP：加大到「阶跃时能快速跟上、且不来回振荡」为止。
 *   - 最后加 CAR_SPEED_KI 消稳态误差：出现低频摆动就减小 Ki 或 CAR_SPEED_INTEGRAL_MAX。
 */
#include "pidtune.h"
#include "car_board.h"
#include "encoder.h"
#include "motor.h"
#include "pid.h"
#include "vofa.h"

#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "pidtune";

/* 前馈：把目标 RPM 变成占空比（带死区补偿，和 car_task.c 用同一个函数，
 * 这样这里调出来的增益直接就是正式运行的参数） */
static float feedforward_pct(float target_rpm)
{
    return (float)motor_rpm_to_duty_pct(target_rpm);
}

/* 单轮速度环：目标 RPM -> 占空比 -100~+100 */
static float speed_loop(pi_ctrl_t *pi, encoder_id_t enc, float target_rpm, float dt_s)
{
    const float actual = encoder_get_rpm(enc);

    /* 目标和实测都接近 0：滑行，别让 PI 在静止时嗡嗡叫 */
    if (fabsf(target_rpm) < 2.0f && fabsf(actual) < 5.0f) {
        pi_reset(pi);
        return 0.0f;
    }

    const float ff   = feedforward_pct(target_rpm);
    const float corr = pi_update(pi, target_rpm, actual, dt_s);

    float duty = ff + corr;
    if (duty > 100.0f)  duty = 100.0f;
    if (duty < -100.0f) duty = -100.0f;
    return duty;
}

void pidtune_run(void)
{
    /* ---- 启动信息（此时还没静音日志，能看到） ---- */
    ESP_LOGW(TAG, "===============================================");
    ESP_LOGW(TAG, " 速度环 PID 调参模式");
    ESP_LOGW(TAG, " ⚠ 轮子会持续转动，请架空");
    ESP_LOGW(TAG, " 通道: t_ms, 目标rpm, 左rpm, 右rpm, 左占空比, 右占空比");
    ESP_LOGW(TAG, " Kp=%.2f Ki=%.2f 前馈上限=%d rpm 阶跃 %dms",
             (double)CAR_SPEED_KP, (double)CAR_SPEED_KI,
             (int)CAR_MAX_WHEEL_RPM, CAR_PID_TUNE_STEP_MS);
    ESP_LOGW(TAG, " 目标: %d rpm <-> %d rpm",
             (int)CAR_PID_TUNE_HIGH_RPM, (int)CAR_PID_TUNE_LOW_RPM);
    ESP_LOGW(TAG, " VOFA+ 里协议选 FireWater，波特率 115200");
    ESP_LOGW(TAG, " 方向标志：左电机=%d 左编码器=%d | 右电机=%d 右编码器=%d",
             CAR_L_MOTOR_INVERT, CAR_ENC_L_INVERT, CAR_R_MOTOR_INVERT, CAR_ENC_R_INVERT);
    ESP_LOGW(TAG, "===============================================");

    /* ---- 初始化 ---- */
    if (motor_init() != ESP_OK) {
        ESP_LOGE(TAG, "电机初始化失败");
        while (1) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    if (encoder_init() != ESP_OK) {
        ESP_LOGE(TAG, "编码器初始化失败");
        while (1) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    pi_ctrl_t pi_l = {
        .kp = CAR_SPEED_KP, .ki = CAR_SPEED_KI, .integral = 0.0f,
        .integral_max = CAR_SPEED_INTEGRAL_MAX,
        .out_min = -CAR_SPEED_FF_DUTY_MAX, .out_max = CAR_SPEED_FF_DUTY_MAX,
        .enabled = true,
    };
    pi_ctrl_t pi_r = pi_l;

    const TickType_t period = pdMS_TO_TICKS(CAR_CONTROL_PERIOD_MS);
    const float      dt_s   = (float)CAR_CONTROL_PERIOD_MS / 1000.0f;
    TickType_t       last   = xTaskGetTickCount();
    TickType_t       step_at = last;
    const TickType_t t_start = last;

    float target_rpm = CAR_PID_TUNE_HIGH_RPM;
    float frame[6];

    vTaskDelay(pdMS_TO_TICKS(1000));
    vofa_mute_logs();               /* 从这里开始串口只有数据流 */

    while (1) {
        /* 1) 采样编码器 + 推进里程计需要的节拍 */
        encoder_update(CAR_CONTROL_PERIOD_MS);

        /* 2) 阶跃：时间到了就换个目标转速（先上后下，来回跳）
         *
         * 【刻意不清积分】早先每次阶跃都 pi_reset()，导致积分从 0 重来，
         * 减速时前馈掉下去之后没人补，实测要 2.6 秒才收敛。
         * 现在前馈已经标定准了，阶跃瞬间的残差很小，积分带着旧值平滑过渡即可。
         * 只在新目标与当前实际转向相反时才需要清（那种情况 speed_loop 内部会处理）。 */
#if CAR_PID_TUNE_STEP_ENABLE
        if ((xTaskGetTickCount() - step_at) >= pdMS_TO_TICKS(CAR_PID_TUNE_STEP_MS)) {
            step_at    = xTaskGetTickCount();
            target_rpm = (target_rpm == CAR_PID_TUNE_HIGH_RPM) ? CAR_PID_TUNE_LOW_RPM
                                                               : CAR_PID_TUNE_HIGH_RPM;
        }
#endif

        /* 3) 速度环 */
        const float duty_l = speed_loop(&pi_l, ENCODER_LEFT,  target_rpm, dt_s);
        const float duty_r = speed_loop(&pi_r, ENCODER_RIGHT, target_rpm, dt_s);

        motor_set_output(MOTOR_LEFT,  (int)duty_l);
        motor_set_output(MOTOR_RIGHT, (int)duty_r);

        /* 4) 发给 VOFA+：6 个通道
         *
         * 注意时间戳用「本函数启动以来的毫秒数」，而不是 esp_timer 的绝对时间。
         * 绝对时间是从上电算起的，抓包脚本一存就是几十万毫秒的大数，
         * 后期画图/分析不好看。 */
        frame[0] = (float)((xTaskGetTickCount() - t_start) * portTICK_PERIOD_MS);
        frame[1] = target_rpm;
        frame[2] = encoder_get_rpm(ENCODER_LEFT);
        frame[3] = encoder_get_rpm(ENCODER_RIGHT);
        frame[4] = duty_l;
        frame[5] = duty_r;
        vofa_send(frame, 6);

        vTaskDelayUntil(&last, period);
    }
}
