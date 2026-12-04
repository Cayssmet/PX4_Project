/**
 * @file    encoder.c
 * @brief   两路正交编码器读出层实现（PCNT 硬件四倍频解码）
 *
 * 全程硬件计数，CPU 只需要周期性读寄存器，不占中断、不丢脉冲。
 * 计数上限设成 ±30000 并开启 accum_count，越过边界会继续累加，
 * 所以长时间跑里程也不会丢数。
 */
#include "encoder.h"
#include "car_board.h"

#include <stdint.h>
#include <stdlib.h>

#include "driver/pulse_cnt.h"
#include "esp_log.h"

static const char *TAG = "encoder";

/* PCNT 计数边界。配合 flags.accum_count，越过边界后仍继续累加。 */
#define ENC_HIGH_LIMIT   ( 30000)
#define ENC_LOW_LIMIT    (-30000)

typedef struct {
    gpio_num_t          pin_a;
    gpio_num_t          pin_b;
    int                 invert;
    pcnt_unit_handle_t  unit;
    int                 last_raw;   /* 上次采样时驱动返回的累计计数 */
    int                 delta;      /* 本周期增量（已过合理性检查） */
    int64_t             total;      /* 软件侧 64 位累计，用于测距，不受硬件累加器上限影响 */
    float               rpm;
} enc_ctx_t;

static enc_ctx_t s_enc[ENCODER_COUNT] = {
    [ENCODER_LEFT] = {
        .pin_a  = CAR_ENC_L_A,
        .pin_b  = CAR_ENC_L_B,
        .invert = CAR_ENC_L_INVERT,
    },
    [ENCODER_RIGHT] = {
        .pin_a  = CAR_ENC_R_A,
        .pin_b  = CAR_ENC_R_B,
        .invert = CAR_ENC_R_INVERT,
    },
};

static bool s_ready = false;

/* ------------------------------------------------------------------------ */

static inline bool pin_valid(gpio_num_t p)
{
    return ((int)p >= 0);
}

/** 输出轴一圈的计数（线数 × 减速比 × 倍频）。里程换算也用它，所以对外公开。 */
float encoder_counts_per_rev(void)
{
    return (float)(CAR_ENCODER_PPR * CAR_ENCODER_GEAR_RATIO * CAR_ENCODER_QUAD_FACTOR);
}

/** 内部短别名 */
static inline float counts_per_rev(void)
{
    return encoder_counts_per_rev();
}

bool encoder_is_configured(void)
{
    for (int i = 0; i < ENCODER_COUNT; i++) {
        if (!pin_valid(s_enc[i].pin_a) || !pin_valid(s_enc[i].pin_b)) {
            return false;
        }
    }
    /* A/B 必须是不同引脚，否则正交解码无意义 */
    return (s_enc[ENCODER_LEFT].pin_a  != s_enc[ENCODER_LEFT].pin_b) &&
           (s_enc[ENCODER_RIGHT].pin_a != s_enc[ENCODER_RIGHT].pin_b);
}

static esp_err_t init_one(enc_ctx_t *e, const char *name)
{
    pcnt_unit_config_t unit_cfg = {
        .high_limit = ENC_HIGH_LIMIT,
        .low_limit  = ENC_LOW_LIMIT,
        .flags.accum_count = 1,     /* 越过边界继续累加 -> 测距不丢数 */
    };

    esp_err_t err = pcnt_new_unit(&unit_cfg, &e->unit);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: 创建 PCNT 单元失败: %s", name, esp_err_to_name(err));
        return err;
    }

    /* 毛刺滤波：电机换向/碳刷噪声会产生窄脉冲，滤掉可避免速度跳变 */
    pcnt_glitch_filter_config_t filter = {
        .max_glitch_ns = CAR_ENCODER_GLITCH_NS,
    };
    pcnt_unit_set_glitch_filter(e->unit, &filter);

    /* 通道 A：A 相边沿，B 相电平 */
    pcnt_chan_config_t chan_a_cfg = {
        .edge_gpio_num  = e->pin_a,
        .level_gpio_num = e->pin_b,
    };
    pcnt_channel_handle_t chan_a = NULL;
    err = pcnt_new_channel(e->unit, &chan_a_cfg, &chan_a);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: 创建通道 A 失败: %s", name, esp_err_to_name(err));
        return err;
    }

    /* 通道 B：B 相边沿，A 相电平 */
    pcnt_chan_config_t chan_b_cfg = {
        .edge_gpio_num  = e->pin_b,
        .level_gpio_num = e->pin_a,
    };
    pcnt_channel_handle_t chan_b = NULL;
    err = pcnt_new_channel(e->unit, &chan_b_cfg, &chan_b);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: 创建通道 B 失败: %s", name, esp_err_to_name(err));
        return err;
    }

    /* 标准四倍频正交解码配置：
     * A 相上升沿减、下降沿加；B 相相反。再配合 level action 实现方向判别。 */
    pcnt_channel_set_edge_action(chan_a,
                                 PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                 PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(chan_a,
                                  PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                  PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_channel_set_edge_action(chan_b,
                                 PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                 PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(chan_b,
                                  PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                  PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    pcnt_unit_add_watch_point(e->unit, ENC_HIGH_LIMIT);
    pcnt_unit_add_watch_point(e->unit, ENC_LOW_LIMIT);

    err = pcnt_unit_enable(e->unit);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: 使能 PCNT 单元失败: %s", name, esp_err_to_name(err));
        return err;
    }

    pcnt_unit_clear_count(e->unit);
    err = pcnt_unit_start(e->unit);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: 启动 PCNT 单元失败: %s", name, esp_err_to_name(err));
        return err;
    }

    e->last_raw = 0;
    e->total    = 0;
    e->delta    = 0;
    e->rpm      = 0.0f;
    return ESP_OK;
}

/* ------------------------------------------------------------------------ */
/* 对外接口                                                                  */
/* ------------------------------------------------------------------------ */

esp_err_t encoder_init(void)
{
    if (s_ready) {
        return ESP_OK;
    }

    if (!encoder_is_configured()) {
        ESP_LOGW(TAG, "编码器引脚尚未配置，闭环调速不可用（退回开环斜坡）。");
        ESP_LOGW(TAG, "请在 main/car_board.h 中填写 CAR_ENC_L_A/B、CAR_ENC_R_A/B。");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = init_one(&s_enc[ENCODER_LEFT], "左轮");
    if (err != ESP_OK) {
        return err;
    }

    err = init_one(&s_enc[ENCODER_RIGHT], "右轮");
    if (err != ESP_OK) {
        return err;
    }

    s_ready = true;
    ESP_LOGI(TAG, "编码器初始化完成：%d 线 × %d 减速比 × %d 倍频 = %d counts/圈",
             CAR_ENCODER_PPR, CAR_ENCODER_GEAR_RATIO, CAR_ENCODER_QUAD_FACTOR,
             CAR_ENCODER_PPR * CAR_ENCODER_GEAR_RATIO * CAR_ENCODER_QUAD_FACTOR);
    return ESP_OK;
}

/** 增量合理性检查的上限。
 *
 * 目的只是识别「累加器回绕」造成的天文数字跳变，所以阈值取得极宽松：
 * 允许一个采样周期内走 2 圈（40000 counts/圈 时即 80000，相当于 6000 RPM 输出轴），
 * 远超 MG310P20 的能力；而回绕跳变是 2^31 量级，两者相差 4 个数量级，绝不会误判。
 *
 * 刻意**不**依赖 CAR_MAX_WHEEL_RPM：那个值需要实测标定，
 * 一旦填小了，高速时的真实增量就会被误杀，RPM 直接读成 0。 */
static int max_plausible_delta(void)
{
    return (int)(counts_per_rev() * 2.0f) + 64;
}

void encoder_update(uint32_t period_ms)
{
    if (!s_ready) {
        return;
    }

    const float cpr   = counts_per_rev();
    const int   max_d = max_plausible_delta();

    for (int i = 0; i < ENCODER_COUNT; i++) {
        enc_ctx_t *e = &s_enc[i];

        int raw = 0;
        if (pcnt_unit_get_count(e->unit, &raw) != ESP_OK) {
            continue;
        }

        const int cur   = e->invert ? -raw : raw;
        int       delta = cur - e->last_raw;
        e->last_raw     = cur;

        /* 增量合理性检查：
         * 40000 counts/圈 时，PCNT 驱动内部的 accum_value 是 int，大约 5 万圈回绕一次，
         * 那一刻算出来的增量会是个天文数字。若不拦，RPM 会瞬间爆表，
         * 闭环会立刻把电机猛抽一下。这里把物理上不可能的增量判为采样异常直接丢弃，
         * 只重建基线，下一周期自然恢复正常。 */
        if (abs(delta) > max_d) {
            delta = 0;
        }

        e->delta  = delta;
        e->total += delta;

        if (period_ms == 0 || cpr <= 0.0f) {
            e->rpm = 0.0f;
        } else {
            /* RPM = (增量 / 每圈计数) × (60000 / 周期ms) */
            e->rpm = ((float)delta / cpr) * (60000.0f / (float)period_ms);
        }
    }
}

int encoder_get_count(encoder_id_t id)
{
    if (id < 0 || id >= ENCODER_COUNT) {
        return 0;
    }
    /* 内部是 int64，这里按 API 收窄成 int（40000 counts/圈 时约 ±5.3 万圈后截断）。
     * 需要大范围里程请用 encoder_get_turns()。 */
    return (int)s_enc[id].total;
}

int encoder_get_delta(encoder_id_t id)
{
    if (id < 0 || id >= ENCODER_COUNT) {
        return 0;
    }
    return s_enc[id].delta;
}

float encoder_get_rpm(encoder_id_t id)
{
    if (id < 0 || id >= ENCODER_COUNT) {
        return 0.0f;
    }
    return s_enc[id].rpm;
}

float encoder_get_turns(encoder_id_t id)
{
    if (id < 0 || id >= ENCODER_COUNT) {
        return 0.0f;
    }
    /* 用 double 做中间运算，避免 int64 先转 float 再除带来的精度损失 */
    return (float)((double)s_enc[id].total / (double)counts_per_rev());
}

void encoder_reset(void)
{
    for (int i = 0; i < ENCODER_COUNT; i++) {
        enc_ctx_t *e = &s_enc[i];
        e->last_raw = 0;
        e->total    = 0;
        e->delta    = 0;
        e->rpm      = 0.0f;

        /* pcnt_unit_clear_count 会同时清零硬件计数器与驱动内部的 accum_value，
         * 所以这里把 last_raw 也归零，保证下一次采样的增量从 0 开始。 */
        if (e->unit != NULL) {
            pcnt_unit_clear_count(e->unit);
        }
    }
    ESP_LOGI(TAG, "编码器计数已清零");
}
