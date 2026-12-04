/**
 * @file    selftest.c
 * @brief   两个排查模式：逐轮测试、编码器监视
 *
 * 【写法】刻意不用结构体、不用枚举、不用跳转表 —— 就是几个顺序执行的函数，
 * 每一步都直接 ESP_LOG 打印。想看懂哪一步，从上往下读即可。
 */
#include "selftest.h"
#include "car_board.h"
#include "motor.h"
#include "encoder.h"
#if CAR_MPU6050_ENABLE
#include "mpu6050.h"
#endif

#include <stdlib.h>
#include <stdio.h>
#include <math.h>

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "selftest";

/* 每轮试探的档位：45% 转不动就加到 70%，再不行给 100% */
static const int s_probe_duty[3] = { 45, 70, 100 };
#define PROBE_MS      500     /* 每个档位试多久 */
#define RUN_MS        600     /* 每个方向测多久 */
#define SETTLE_MS     250     /* 换向前先滑行，等轮子停稳 */
#define MIN_COUNTS    30      /* 少于这么多计数 = 基本没转 */
#define SAMPLE_MS     20      /* 编码器采样周期 */

/* ------------------------------------------------------------------------ */
/* 编码器边沿计数（纯软件，和 PCNT 独立，用来区分"没信号"和"PCNT 不数"）      */
/* ------------------------------------------------------------------------ */

static volatile uint32_t s_edge[4];   /* 0=左A 1=左B 2=右A 3=右B */

static void IRAM_ATTR on_edge(void *arg)
{
    volatile uint32_t *p = (volatile uint32_t *)arg;
    if (p != NULL) {
        (*p)++;
    }
}

/** 给某个编码器脚装一个"数跳变"的中断 */
static void edge_counter_on(int idx, gpio_num_t pin)
{
    if ((int)pin < 0) {
        return;
    }

    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "GPIO 中断服务安装失败: %s", esp_err_to_name(err));
        return;
    }

    const gpio_config_t io = {
        .pin_bit_mask = (1ULL << (int)pin),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_ANYEDGE,
    };

    if (gpio_config(&io) != ESP_OK ||
        gpio_isr_handler_add(pin, on_edge, (void *)&s_edge[idx]) != ESP_OK) {
        ESP_LOGW(TAG, "GPIO%d 边沿计数安装失败", (int)pin);
    }
}

/* ------------------------------------------------------------------------ */
/* 采样：在 ms 毫秒内累计某一轮编码器的增量                                   */
/* ------------------------------------------------------------------------ */

/** 只累计某一个轮子的编码器增量 */
static int sample_one(encoder_id_t enc, int ms)
{
    int sum = 0;

    for (int i = 0; i < ms / SAMPLE_MS; i++) {
        vTaskDelay(pdMS_TO_TICKS(SAMPLE_MS));
        encoder_update(SAMPLE_MS);
        sum += encoder_get_delta(enc);
    }
    return sum;
}

static void count_to_rpm_text(int counts, int ms, char *buf, int len)
{
    const float cpr = encoder_counts_per_rev();
    const int   rpm = (cpr > 0.0f && ms > 0)
                    ? (int)(((float)counts / cpr) * (60000.0f / (float)ms))
                    : 0;
    snprintf(buf, len, "%d rpm", rpm);
}

/* ------------------------------------------------------------------------ */
/* 模式一：逐轮测试                                                          */
/* ------------------------------------------------------------------------ */

/** 找出这一轮"给多少占空比能转起来"，返回 0 表示三档都不动 */
static int find_duty(motor_id_t mot, encoder_id_t enc)
{
    for (int i = 0; i < 3; i++) {
        const int d = s_probe_duty[i];

        ESP_LOGI(TAG, "  试 %d%% 占空比 %d ms……", d, PROBE_MS);
        motor_set_output(mot, d);
        const int counts = sample_one(enc, PROBE_MS);
        motor_set_output(mot, 0);
        sample_one(enc, SETTLE_MS);

        if (abs(counts) >= MIN_COUNTS) {
            ESP_LOGI(TAG, "  -> %d%% 能转（%+d counts）", d, counts);
            return d;
        }
        ESP_LOGW(TAG, "  -> %d%% 没转（%+d counts）", d, counts);
    }
    return 0;
}

static void test_one_wheel(const char *name, motor_id_t mot, encoder_id_t enc,
                           int now_invert)
{
    ESP_LOGI(TAG, "---- %s ----", name);

    sample_one(enc, SAMPLE_MS);            /* 对齐基线 */

    const int duty = find_duty(mot, enc);
    if (duty == 0) {
        ESP_LOGE(TAG, "  ❌ %s：给到 100%% 也不动", name);
        ESP_LOGE(TAG, "     轮子也不转 -> 查 VM 电压(≥5.5V)/共地/模块 EN-STBY");
        ESP_LOGE(TAG, "     轮子转但没数 -> 查编码器 VCC/GND 与 A/B");
        return;
    }

    motor_set_output(mot, duty);
    const int fwd = sample_one(enc, RUN_MS);
    motor_set_output(mot, 0);
    sample_one(enc, SETTLE_MS);

    motor_set_output(mot, -duty);
    const int rev = sample_one(enc, RUN_MS);
    motor_set_output(mot, 0);
    sample_one(enc, SETTLE_MS);

    char fwd_txt[16];
    char rev_txt[16];
    count_to_rpm_text(fwd, RUN_MS, fwd_txt, sizeof(fwd_txt));
    count_to_rpm_text(rev, RUN_MS, rev_txt, sizeof(rev_txt));

    ESP_LOGI(TAG, "  正转 %+d counts (%s)，反转 %+d counts (%s)",
             fwd, fwd_txt, rev, rev_txt);

    if (abs(fwd) < MIN_COUNTS || abs(rev) < MIN_COUNTS) {
        ESP_LOGE(TAG, "  ❌ %s：只有一个方向有读数 -> 编码器缺相（查 A/B 两根线）", name);
        return;
    }
    if ((fwd > 0) == (rev > 0)) {
        ESP_LOGE(TAG, "  ❌ %s：正反转读数同号 -> 编码器 A/B 接反或只有一相", name);
        return;
    }
    if (fwd > 0) {
        ESP_LOGI(TAG, "  ✅ %s 自洽（正转读正、反转读负）", name);
        return;
    }

    ESP_LOGE(TAG, "  ❌ %s 电机方向反了", name);
    ESP_LOGE(TAG, "     -> 把 car_board.h 第 3 节里对应的 MOTOR_INVERT 改成 %d",
             now_invert ? 0 : 1);
}

void selftest_run(void)
{
    ESP_LOGW(TAG, "===============================================");
    ESP_LOGW(TAG, " 逐轮自检（CAR_SELFTEST_ON_BOOT = 1）");
    ESP_LOGW(TAG, " ⚠ 请先把车架起来，让两个轮子悬空");
    ESP_LOGW(TAG, "===============================================");

    for (int i = 3; i > 0; i--) {
        ESP_LOGW(TAG, " %d ...", i);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    test_one_wheel("左轮", MOTOR_LEFT,  ENCODER_LEFT,  CAR_L_MOTOR_INVERT);
    vTaskDelay(pdMS_TO_TICKS(300));
    test_one_wheel("右轮", MOTOR_RIGHT, ENCODER_RIGHT, CAR_R_MOTOR_INVERT);

    /* 两轮一起正转，让人眼看是不是都朝前 */
    ESP_LOGI(TAG, "---- 两轮一起前进 1.2 秒，请看是不是都朝车头方向滚 ----");
    motor_set_output(MOTOR_LEFT, 70);
    motor_set_output(MOTOR_RIGHT, 70);
    sample_one(ENCODER_LEFT, 1200);
    motor_set_output(MOTOR_LEFT, 0);
    motor_set_output(MOTOR_RIGHT, 0);

    ESP_LOGW(TAG, " 若两轮朝相反方向滚 -> 把 CAR_SWAP_LR 改成 %d 试一次",
             CAR_SWAP_LR ? 0 : 1);
    ESP_LOGW(TAG, " 排查完把 CAR_SELFTEST_ON_BOOT 改回 0 再烧录");
    ESP_LOGW(TAG, "===============================================");

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

/* ------------------------------------------------------------------------ */
/* 模式二：编码器监视（只读，不驱动电机）                                     */
/* ------------------------------------------------------------------------ */

void selftest_encoder_monitor(void)
{
    ESP_LOGW(TAG, "===============================================");
    ESP_LOGW(TAG, " 编码器监视（CAR_ENCODER_MONITOR = 1）");
    ESP_LOGW(TAG, " ⚠ 不驱动电机，请用手慢慢转轮子");
    ESP_LOGW(TAG, " 手转一圈 ≈ %d counts；每 500ms 打印一行",
             (int)encoder_counts_per_rev());
    ESP_LOGW(TAG, "===============================================");

    if (encoder_init() != ESP_OK) {
        ESP_LOGE(TAG, "编码器初始化失败：检查 car_board.h 第 3 节的四个编码器脚");
        while (1) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    edge_counter_on(0, CAR_ENC_L_A);
    edge_counter_on(1, CAR_ENC_L_B);
    edge_counter_on(2, CAR_ENC_R_A);
    edge_counter_on(3, CAR_ENC_R_B);

    uint32_t tick = 0;
    uint32_t prev[4] = { 0, 0, 0, 0 };

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(500));
        encoder_update(500);

        uint32_t delta[4];
        for (int i = 0; i < 4; i++) {
            delta[i] = s_edge[i] - prev[i];
            prev[i]   = s_edge[i];
        }

        ESP_LOGI(TAG, "[%4u] 左 PCNT %+7d (Δ%+4d) 边沿 A%5u B%5u | "
                      "右 PCNT %+7d (Δ%+4d) 边沿 A%5u B%5u",
                 (unsigned)tick,
                 encoder_get_count(ENCODER_LEFT), encoder_get_delta(ENCODER_LEFT),
                 (unsigned)delta[0], (unsigned)delta[1],
                 encoder_get_count(ENCODER_RIGHT), encoder_get_delta(ENCODER_RIGHT),
                 (unsigned)delta[2], (unsigned)delta[3]);

        /* 每 2 秒判读一次 */
        if ((++tick % 4) == 0) {
            const bool la = s_edge[0] > 0, lb = s_edge[1] > 0;
            const bool ra = s_edge[2] > 0, rb = s_edge[3] > 0;

            if (!la && !lb && !ra && !rb) {
                ESP_LOGW(TAG, "判读：四根脚都没跳变 -> 编码器没供电或引脚号全错");
            } else if (la && lb && ra && rb) {
                ESP_LOGI(TAG, "判读：四根脚都活着");
            } else {
                ESP_LOGW(TAG, "判读：左A=%d 左B=%d 右A=%d 右B=%d（1=有信号）",
                         la, lb, ra, rb);
                if (lb && ra && !la && !rb) {
                    ESP_LOGW(TAG, "  -> 左B 与 右A 是同一个编码器的两相，接错位置了");
                }
            }
        }
    }
}

/* ------------------------------------------------------------------------ */
/* 陀螺仪零漂测试：只读 MPU6050，绝不驱动电机                                 */
/* ------------------------------------------------------------------------ */

void selftest_gyro_monitor(void)
{
    ESP_LOGW(TAG, "===============================================");
    ESP_LOGW(TAG, " 陀螺仪零漂测试（CAR_GYRO_TEST_MODE = 1）");
    ESP_LOGW(TAG, " 本模式**不驱动电机**，只读陀螺仪");
    ESP_LOGW(TAG, " ⚠ 标定期间（约 3 秒）请勿触碰车体");
    ESP_LOGW(TAG, "===============================================");

    for (int i = 3; i > 0; i--) {
        ESP_LOGW(TAG, " %d ...", i);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    if (mpu6050_init() != ESP_OK) {
        ESP_LOGE(TAG, "MPU6050 初始化/标定失败");
        ESP_LOGE(TAG, "  ① 检查 SDA=IO19 / SCL=IO22、VCC=3.3V");
        ESP_LOGE(TAG, "  ② AD0 接 GND 时地址为 0x68");
        while (1) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    ESP_LOGW(TAG, "===============================================");
    ESP_LOGW(TAG, " 标定完成，零偏 %.3f°/s" , (double)mpu6050_get_bias_dps());
    ESP_LOGW(TAG, " 现在把车放着【绝对不要动】，测试 %d 秒", CAR_GYRO_MONITOR_MS / 1000);
    ESP_LOGW(TAG, " 下面是纯 CSV：t_ms,零偏°/s,角速度°/s,累积航向°");
    ESP_LOGW(TAG, "===============================================");
    vTaskDelay(pdMS_TO_TICKS(1000));

    const TickType_t t0    = xTaskGetTickCount();
    const uint32_t   total = CAR_GYRO_MONITOR_MS / CAR_GYRO_MONITOR_PERIOD_MS;
    const float      dt_s  = (float)CAR_GYRO_MONITOR_PERIOD_MS / 1000.0f;

    float yaw_max = 0.0f;
    float yaw_min = 0.0f;

    for (uint32_t i = 0; i < total; i++) {
        vTaskDelay(pdMS_TO_TICKS(CAR_GYRO_MONITOR_PERIOD_MS));
        mpu6050_update(dt_s);

        const float yaw  = mpu6050_get_yaw_deg();
        const float rate = mpu6050_get_rate_dps();

        if (i == 0) {
            yaw_max = yaw_min = yaw;
        } else {
            if (yaw > yaw_max) yaw_max = yaw;
            if (yaw < yaw_min) yaw_min = yaw;
        }

        const uint32_t t_ms = (uint32_t)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS);

        /* 纯 CSV，抓包脚本直接存，分析脚本直接读 */
        printf("%u,%.4f,%.4f,%.4f\n",
               (unsigned)t_ms,
               (double)mpu6050_get_bias_dps(),
               (double)rate,
               (double)yaw);
        fflush(stdout);        /* 不刷新的话可能攒在缓冲区里，抓不到 */
    }

    /* ---- 汇总 ---- */
    const float el_s = (float)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS) / 1000.0f;
    const float yaw  = mpu6050_get_yaw_deg();
    const float drift_rate = (el_s > 0.0f) ? (yaw / el_s) : 0.0f;

    ESP_LOGW(TAG, "===============================================");
    ESP_LOGW(TAG, " 测试结束：%.1f 秒", (double)el_s);
    ESP_LOGW(TAG, " 累积漂移 %+.3f 度，平均漂移率 %+.4f °/s", (double)yaw, (double)drift_rate);
    ESP_LOGW(TAG, " 航向极值范围 %.3f 度", (double)(yaw_max - yaw_min));

    if (fabsf(yaw) < 1.0f) {
        ESP_LOGI(TAG, " 判读：1 分钟内漂移 < 1 度 -> 标定良好");
    } else if (fabsf(yaw) < 5.0f) {
        ESP_LOGW(TAG, " 判读：1 分钟漂 %.1f 度 -> 可接受（单次转向约 1 秒，影响很小）",
                 (double)fabsf(yaw));
    } else {
        ESP_LOGE(TAG, " 判读：1 分钟漂 %.1f 度 -> 零偏没标好或温漂严重",
                 (double)fabsf(yaw));
        ESP_LOGE(TAG, "     ① 断电重启，上电后立刻松手");
        ESP_LOGE(TAG, "     ② 检查 MPU 是否水平安装");
    }
    /* ---- 刻度自检：分步提示，告诉你什么时候转、转多久、什么时候停 ---- */
    ESP_LOGW(TAG, "===============================================");
    ESP_LOGW(TAG, " 【刻度自检】请按提示操作，不要提前转");
    ESP_LOGW(TAG, "===============================================");

    /* 1) 静止准备 5 秒 */
    for (int i = 5; i > 0; i--) {
        ESP_LOGW(TAG, ">>> 准备：%d 秒后开始转动，请保持车体静止", i);
        for (int k = 0; k < 10; k++) {          /* 1 秒内持续采样，保证积分不断档 */
            vTaskDelay(pdMS_TO_TICKS(100));
            mpu6050_update(0.1f);
        }
    }

    /* 2) 开始转：提示后持续采样 8 秒，你在这段时间内转满一圈 */
    ESP_LOGW(TAG, ">>> ★★★ 现在开始！原地慢慢转一整圈（约 3~5 秒）★★★");
    const float yaw_start = mpu6050_get_yaw_deg();
    float       peak_rate = 0.0f;

    for (int k = 0; k < 80; k++) {              /* 80 × 100ms = 8 秒 */
        vTaskDelay(pdMS_TO_TICKS(100));
        mpu6050_update(0.1f);

        const float r = mpu6050_get_rate_dps();
        if (fabsf(r) > fabsf(peak_rate)) {
            peak_rate = r;
        }
        printf("0,%.4f,%.4f,%.4f\n",
               (double)mpu6050_get_bias_dps(),
               (double)r,
               (double)(mpu6050_get_yaw_deg() - yaw_start));
        fflush(stdout);
    }

    /* 3) 停：提示你停手，然后读结果 */
    ESP_LOGW(TAG, ">>> ■■■ 停！请保持车体静止，等待结果 ■■■");
    vTaskDelay(pdMS_TO_TICKS(1000));

    const float turned = mpu6050_get_yaw_deg() - yaw_start;

    /* 4) 结果判读 */
    ESP_LOGW(TAG, "===============================================");
    ESP_LOGW(TAG, " 刻度自检结果：转动期间航向变化 %+.1f 度", (double)turned);
    ESP_LOGW(TAG, " 转动期间角速度峰值 %+.1f °/s", (double)peak_rate);

    if (fabsf(peak_rate) < 30.0f) {
        ESP_LOGE(TAG, " 判读：角速度峰值太小，没采到明显转动（车没转或没被感知）");
        ESP_LOGE(TAG, "       请重做一次，并在 >>> 提示出现后再转");
    } else if (fabsf(turned) > 330.0f && fabsf(turned) < 390.0f) {
        ESP_LOGI(TAG, " 判读：转了约一圈，刻度正确（%.1f 度）", (double)turned);
    } else if (fabsf(turned) > 150.0f && fabsf(turned) < 210.0f) {
        ESP_LOGE(TAG, " 判读：只显示约半圈 -> 量程配置差一倍，告诉我");
    } else if (fabsf(turned) > 690.0f && fabsf(turned) < 750.0f) {
        ESP_LOGE(TAG, " 判读：显示约两圈 -> 量程配置差一倍（反方向），告诉我");
    } else {
        ESP_LOGW(TAG, " 判读：转动角度 %.1f 度不在标准值内，把这段日志发我看", (double)turned);
    }
    ESP_LOGW(TAG, "===============================================");

    /* 之后持续输出，方便继续抓包 */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
