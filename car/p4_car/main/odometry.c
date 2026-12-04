/**
 * @file    odometry.c
 * @brief   里程计实现（差速小车航迹推算）
 */
#include "odometry.h"
#include "car_board.h"
#include "encoder.h"

#include <string.h>
#include "esp_log.h"

static const char *TAG = "odometry";

static odometry_t s_odom;
static bool       s_ready = false;

/* ------------------------------------------------------------------------ */

esp_err_t odometry_init(void)
{
    /* encoder_init() 是幂等的：已经初始化过就直接返回 OK */
    esp_err_t err = encoder_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "编码器不可用，里程计无法工作");
        return err;
    }

    memset(&s_odom, 0, sizeof(s_odom));
    s_ready = true;

    ESP_LOGI(TAG, "里程计就绪：轮径 %d mm / 轮距 %d mm / 每毫米 %d 计数",
             (int)CAR_WHEEL_DIAMETER_MM, (int)CAR_TRACK_WIDTH_MM,
             (int)(encoder_counts_per_rev() / (CAR_PI * CAR_WHEEL_DIAMETER_MM)));
    return ESP_OK;
}

void odometry_update(uint32_t period_ms)
{
    if (!s_ready || period_ms == 0) {
        return;
    }

    /* 每毫米对应的计数：一圈计数 / 一圈周长 */
    const float base_mm_per_count = (CAR_PI * CAR_WHEEL_DIAMETER_MM) / encoder_counts_per_rev();

    /* 左右轮各自的修正系数：补偿两个轮子实际直径/阻力的细微差异。
     * 不做这一步的话，速度环两个轮子都跟住了目标，车还是会慢慢偏。 */
    const float mm_l = base_mm_per_count * CAR_WHEEL_L_SCALE;
    const float mm_r = base_mm_per_count * CAR_WHEEL_R_SCALE;

    /* encoder_get_delta 返回的已经是「已按 CAR_ENC_*_INVERT 修正过」的增量 */
    const float dl = (float)encoder_get_delta(ENCODER_LEFT)  * mm_l;
    const float dr = (float)encoder_get_delta(ENCODER_RIGHT) * mm_r;

    s_odom.left_mm  += dl;
    s_odom.right_mm += dr;
    s_odom.dist_mm  += (dl + dr) * 0.5f;

    /* 差速转向：右轮走得比左轮多 -> 车体逆时针转（左转）为正 */
    const float dtheta_deg = (dr - dl) / CAR_TRACK_WIDTH_MM * (180.0f / CAR_PI);
    s_odom.heading_deg += dtheta_deg;

    const float dt = (float)period_ms / 1000.0f;
    s_odom.speed_mm_s = ((dl + dr) * 0.5f) / dt;
    s_odom.turn_dps   = dtheta_deg / dt;
}

const odometry_t *odometry_get(void)
{
    return &s_odom;
}

void odometry_reset_pose(void)
{
    s_odom.left_mm     = 0.0f;
    s_odom.right_mm    = 0.0f;
    s_odom.dist_mm     = 0.0f;
    s_odom.heading_deg = 0.0f;
    s_odom.speed_mm_s  = 0.0f;
    s_odom.turn_dps    = 0.0f;
}

bool odometry_is_ready(void)
{
    return s_ready;
}
