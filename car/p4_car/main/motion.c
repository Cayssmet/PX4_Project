/**
 * @file    motion.c
 * @brief   位置环实现（平方根速度规划 + 差速运动学换算）
 */
#include "motion.h"
#include "car_board.h"

#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "motion";

/** 规划模式 */
typedef enum {
    MODE_NONE = 0,
    MODE_MOVE,      /* 直线定位（mm, mm/s, mm/s²） */
    MODE_TURN,      /* 原地转角（度, 度/s, 度/s²） */
} motion_mode_t;

static motion_state_t s_state      = MOTION_IDLE;
static motion_mode_t  s_mode       = MODE_NONE;
static float          s_delta      = 0.0f;   /* 目标相对位移 */
static float          s_cruise     = 0.0f;   /* 巡航速度（MOVE: mm/s，TURN: deg/s） */
static float          s_origin     = 0.0f;   /* 启动时刻的位置基准 */
static bool           s_origin_set = false;
static TickType_t     s_start_tick = 0;

/* 直线保持状态 */
static float s_head_origin  = 0.0f;   /* 启动时的航向 */
static bool  s_head_set     = false;
static float s_sync_integ   = 0.0f;   /* 纠偏积分（mm·s） */
static float s_sync_w       = 0.0f;   /* 当前纠偏角速度（输出，带斜率限制） */

/* 缓启动状态：上一周期实际输出的速度/角速度指令 */
static float s_v_cmd = 0.0f;
static float s_w_cmd = 0.0f;

/* ------------------------------------------------------------------------ */
/* 速度上限换算                                                              */
/* ------------------------------------------------------------------------ */

float motion_max_linear_mm_s(void)
{
    /* v = RPM/60 × π × 轮径 */
    return (CAR_MAX_WHEEL_RPM / 60.0f) * CAR_PI * CAR_WHEEL_DIAMETER_MM;
}

float motion_max_turn_rate_dps(void)
{
    /* 原地旋转时左右轮反向满速 -> ω = 2v / 轮距（弧度），再转成度 */
    return (2.0f * motion_max_linear_mm_s() / CAR_TRACK_WIDTH_MM) * (180.0f / CAR_PI);
}

static int clamp_pct(int v)
{
    if (v <= 0)   return 0;
    if (v > 100)  return 100;
    return v;
}

/* ------------------------------------------------------------------------ */
/* 生命周期                                                                  */
/* ------------------------------------------------------------------------ */

esp_err_t motion_init(void)
{
    s_state      = MOTION_IDLE;
    s_mode       = MODE_NONE;
    s_delta      = 0.0f;
    s_cruise     = 0.0f;
    s_origin     = 0.0f;
    s_origin_set = false;
    s_start_tick = 0;
    s_head_origin = 0.0f;
    s_head_set    = false;
    s_sync_integ  = 0.0f;
    s_sync_w      = 0.0f;
    return ESP_OK;
}

/* 本次指令的超时时刻。按「理论需要多久」动态算，而不是固定 15 秒：
 * 固定值对 5 米这种长距离根本不够（5m @ 300mm/s ≈ 17 秒）。 */
static TickType_t s_deadline = 0;

static void start_common(motion_mode_t mode, float delta, int speed_pct, float max_rate)
{
    const int pct = (speed_pct <= 0) ? CAR_DEFAULT_SPEED_PCT : clamp_pct(speed_pct);

    s_mode       = mode;
    s_delta      = delta;
    s_cruise     = ((float)pct / 100.0f) * max_rate;
    s_origin_set = false;               /* 基准在第一次 update 时惰性捕获 */
    s_start_tick = xTaskGetTickCount();
    s_state      = MOTION_MOVING;

    /* 超时 = 理论耗时 × 3 + 3 秒，且不低于 CAR_POS_TIMEOUT_MS。
     * 乘 3 是给「起步慢、中途打滑、纠偏」留余量。 */
    const float cruise = (s_cruise > 1.0f) ? s_cruise : 1.0f;
    uint32_t ms = (uint32_t)(fabsf(delta) / cruise * 1000.0f * 3.0f) + 3000U;
    if (ms < (uint32_t)CAR_POS_TIMEOUT_MS) {
        ms = CAR_POS_TIMEOUT_MS;
    }
    s_deadline = s_start_tick + pdMS_TO_TICKS(ms);

    /* 航向/纠偏状态复位 */
    s_head_set   = false;
    s_sync_integ = 0.0f;
    s_sync_w     = 0.0f;

    /* 缓启动：从 0 开始，避免位置指令一下发就满速冲出去 */
    s_v_cmd = 0.0f;
    s_w_cmd = 0.0f;
}

/** 每周期最多变化多少（缓启动 / 缓停）
 *
 * 单位换算：ramp 是「每秒允许变化多少」(mm/s²)，乘 dt 得到本周期允许的增量。
 * 用「限斜率」而不是「固定步长」的好处：巡航速度变了不用重调参数，
 * 而且加减速的物理含义明确（就是加速度）。 */
static float slew_limit(float cmd, float target, float max_rate, float dt_s)
{
    const float step = max_rate * dt_s;

    if (target > cmd + step) return cmd + step;
    if (target < cmd - step) return cmd - step;
    return target;
}

void motion_start_move(float mm, int speed_pct)
{
    start_common(MODE_MOVE, mm, speed_pct, motion_max_linear_mm_s());
    ESP_LOGI(TAG, "直线定位：%d mm，巡航 %d mm/s", (int)mm, (int)s_cruise);
}

void motion_start_turn(float deg, int speed_pct)
{
    start_common(MODE_TURN, deg, speed_pct, motion_max_turn_rate_dps());
    ESP_LOGI(TAG, "转角定位：%d 度（正=左转），巡航 %d 度/秒", (int)deg, (int)s_cruise);
}

void motion_abort(void)
{
    s_mode = MODE_NONE;
    if (motion_is_active()) {
        s_state = MOTION_ABORTED;
        ESP_LOGW(TAG, "位置指令被中止");
    }
}

void motion_clear_result(void)
{
    if (!motion_is_active()) {
        s_state = MOTION_IDLE;
        s_mode  = MODE_NONE;
    }
}

motion_state_t motion_get_state(void)
{
    return s_state;
}

void motion_mark_pending(void)
{
    /* 单次 enum 写入，对齐的 int 存取在 RISC-V 上是原子的，
     * 所以从别的任务调用也是安全的。 */
    s_state = MOTION_PENDING;
}

bool motion_is_active(void)
{
    return (s_state == MOTION_PENDING || s_state == MOTION_MOVING);
}

bool motion_is_executing(void)
{
    return (s_state == MOTION_MOVING);
}

/* ------------------------------------------------------------------------ */
/* 位置环步进                                                                */
/* ------------------------------------------------------------------------ */

void motion_update(float dist_mm, float heading_deg,
                   float *out_v_mm_s, float *out_w_dps)
{
    if (out_v_mm_s) *out_v_mm_s = 0.0f;
    if (out_w_dps)  *out_w_dps  = 0.0f;

    if (s_state != MOTION_MOVING) {
        return;
    }

    /* 超时保护：卡住、打滑、或者巡航速度小到推不动轮子时，
     * 如果不兜底就会一直"努力"下去，车却不动。
     * 时限是按本段距离和巡航速度算出来的（见 start_common）。 */
    if ((int32_t)(xTaskGetTickCount() - s_deadline) >= 0) {
        ESP_LOGW(TAG, "位置指令超时，放弃");
        s_state = MOTION_TIMEOUT;
        return;
    }

    const bool  straight = (s_mode == MODE_MOVE);
    const float now_raw  = straight ? dist_mm : heading_deg;

    /* 惰性捕获基准：start 时还不知道当前位姿，第一次 update 时记下来 */
    if (!s_origin_set) {
        s_origin     = now_raw;
        s_origin_set = true;
    }

    const float travelled = now_raw - s_origin;
    const float rem       = s_delta - travelled;   /* 还差多少 */

    const float tol = straight ? CAR_POS_TOL_MM : CAR_POS_TOL_DEG;

    if (fabsf(rem) <= tol) {
        s_state = MOTION_DONE;
        ESP_LOGI(TAG, "%s到位：目标 %d，实际 %d",
                 straight ? "直线" : "转角", (int)s_delta, (int)travelled);
        return;
    }

    /* 平方根速度规划：v = min(巡航速度, sqrt(2·a·|剩余距离|))
     * 根号里那一项就是「以减速度 a 刹车到 0 所需距离对应的速度上限」，
     * 所以进入减速区后自然平滑降速，到点速度≈0。 */
    const float accel   = straight ? CAR_POS_ACCEL_MM_S2 : CAR_POS_ANG_ACCEL_DPS2;
    const float v_brake = sqrtf(2.0f * accel * fabsf(rem));
    float       v       = fminf(s_cruise, v_brake);

    if (rem < 0.0f) {
        v = -v;
    }

    /* ---- 缓启动：限制加速度，别一下把速度目标拉满 ----
     *
     * 平方根规划只保证「减速段」平滑（因为它按刹车距离倒推），
     * 起步段是直接从 0 跳到巡航速度的 —— 对轮子来说就是"猛冲一下"，
     * 在平整地面上很容易原地打滑，编码器读数瞬间失真。
     *
     * 这里对**速度指令**本身限斜率：每秒最多变化 CAR_START_ACCEL_MM_S2。
     * 注意这是给位置环的输出加缓启动，不是给电机占空比加斜坡
     * （占空比斜坡在 car_task.c 里已经有了，是给开环模式用的）。 */
    const float dt = (float)CAR_CONTROL_PERIOD_MS / 1000.0f;

    s_v_cmd = slew_limit(s_v_cmd, v, CAR_START_ACCEL_MM_S2, dt);
    v       = s_v_cmd;

    if (straight) {
        float w = 0.0f;

        /* ---- 直线保持：累积偏差 + PI 修正（能纠到 0） ----
         *
         * 【为什么必须带积分】
         * 纯比例控制存在稳态误差：偏差=0 时输出=0，而左右轮本身总有速度差
         * （轮径/阻力/打滑），所以车只能停在「输出刚好抵消漂移」的非零偏差上：
         *   稳态偏差 = 系统速度差 × 车速 / (Kp × 轮距)
         * 实测 1% 速度差就会留下 2.4mm 的固定偏差。
         * 积分项累积历史偏差，最终提供一个「不需要偏差就能维持」的偏置输出，
         * 才能把偏差真正压到 0。这是 P 和 PI 的本质区别。
         *
         * 【参数怎么来的】
         * 按二阶系统设计，取 ζ=0.7（不振荡的临界阻尼）、ωn=1 rad/s：
         *   k  = 轮距 × π/180 = 141.7 × 0.01745 = 2.473
         *   Kp = 2ζωn / k      = 2×0.7×1 / 2.473 = 0.57
         *   Ki = ωn² / k       = 1 / 2.473       = 0.40
         *
         * 【为什么不用阈值开关】
         * 试过三态开关（超阈值才纠、回死区就停），车走成锯齿：纠一下、漂一段、
         * 再纠一下，肉眼是左右摆。而且开关式平均输出只有标称值的一半。
         *
         * 纯编码器方案修不了「两个轮子同时打滑」和「地面横向坡度」——
         * 那是物理上限；如果偏差方向稳定，优先标定 CAR_WHEEL_L/R_SCALE。 */
#if CAR_STRAIGHT_HOLD_ENABLE
        if (!s_head_set) {
            s_head_origin = heading_deg;
            s_head_set    = true;
        }

        /* 左右轮累计行程差，单位 mm；正 = 右轮走得多 = 车偏左 */
        const float diff_mm = (heading_deg - s_head_origin)
                              * (CAR_PI / 180.0f) * CAR_TRACK_WIDTH_MM;

        float w_target = 0.0f;

        /* 死区只挡编码器量化噪声（1 count = 3.8µm），不影响纠到 0 */
        if (fabsf(diff_mm) > CAR_SYNC_DEADBAND_MM) {
            /* 积分只在死区外累积：避免在 0 附近来回积分造成缓慢摆动 */
            s_sync_integ += diff_mm * dt;

            if (s_sync_integ >  CAR_SYNC_INTEG_MAX) s_sync_integ =  CAR_SYNC_INTEG_MAX;
            if (s_sync_integ < -CAR_SYNC_INTEG_MAX) s_sync_integ = -CAR_SYNC_INTEG_MAX;

            /* 偏左(正) -> 往右纠(负角速度) */
            w_target = -(CAR_SYNC_KP * diff_mm + CAR_SYNC_KI * s_sync_integ);

            if (w_target >  CAR_SYNC_W_MAX_DPS) w_target =  CAR_SYNC_W_MAX_DPS;
            if (w_target < -CAR_SYNC_W_MAX_DPS) w_target = -CAR_SYNC_W_MAX_DPS;
        }

        /* 限斜率：别从 0 突变到满输出 */
        s_sync_w = slew_limit(s_sync_w, w_target, CAR_SYNC_RAMP_DPS2, dt);
        w        = s_sync_w;
#else
        w = 0.0f;
#endif

        /* 角速度也限斜率：航向环在起步瞬间会有个跳变，
         * 不加限制的话左右轮目标转速会突变，车头会抖一下。 */
        s_w_cmd = slew_limit(s_w_cmd, w, CAR_START_ACCEL_DPS2, dt);

        *out_v_mm_s = v;
        *out_w_dps  = s_w_cmd;
    } else {
        /* 原地转角同样限斜率 */
        s_w_cmd = slew_limit(s_w_cmd, v, CAR_POS_ANG_ACCEL_DPS2, dt);

        *out_w_dps  = s_w_cmd;
        *out_v_mm_s = 0.0f;
    }
}

/* ------------------------------------------------------------------------ */
/* 动作 -> (v, ω)                                                            */
/* ------------------------------------------------------------------------ */

void motion_action_to_vw(car_dir_t dir, int speed_pct,
                         float *out_v_mm_s, float *out_w_dps)
{
    if (out_v_mm_s) *out_v_mm_s = 0.0f;
    if (out_w_dps)  *out_w_dps  = 0.0f;

    if (speed_pct <= 0) {
        return;                         /* 0 或负 -> 停止 */
    }

    const float sp    = (float)clamp_pct(speed_pct) / 100.0f;
    const float v_max = motion_max_linear_mm_s();
    const float w_max = motion_max_turn_rate_dps();

    switch (dir) {
    case CAR_FORWARD:
        *out_v_mm_s =  sp * v_max;
        break;

    case CAR_BACKWARD:
        *out_v_mm_s = -sp * v_max;
        break;

    case CAR_LEFT:
        /* 弧线左转：边走边转，各取一半 */
        *out_v_mm_s =  sp * v_max * 0.5f;
        *out_w_dps  =  sp * w_max * 0.5f;
        break;

    case CAR_RIGHT:
        *out_v_mm_s =  sp * v_max * 0.5f;
        *out_w_dps  = -sp * w_max * 0.5f;
        break;

    case CAR_SPIN_LEFT:
        /* 原地左转：只有角速度，逆时针为正 */
        *out_w_dps  =  sp * w_max;
        break;

    case CAR_SPIN_RIGHT:
        *out_w_dps  = -sp * w_max;
        break;

    case CAR_STOP:
    default:
        break;
    }
}
