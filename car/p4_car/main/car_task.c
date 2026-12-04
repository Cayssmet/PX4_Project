/**
 * @file    car_task.c
 * @brief   底盘控制任务实现：指令队列 + 固定周期 + 位置环/速度环串级
 *
 * 串级结构（都在本任务里串行计算，所以不存在两个任务抢电机）：
 *
 *   位置指令(mm/度) ─► 位置环 motion.c ─► (v, ω)
 *                                          │
 *   速度指令(动作)  ─► 动作语义 + 斜坡 ─────┤
 *                                          ▼
 *                              差速运动学 → 左右轮目标 RPM
 *                                          │
 *   编码器实测 RPM ─────────────────────────► 速度环 PI → 占空比
 *
 * 【单写者】整个工程只有本任务调用 car_set_wheel_output() /
 * car_set_wheel_speed() 输出电机，所以电机状态没有竞态。
 *
 * 【锁序】本文件的 s_lock 与 car.c 的互斥锁从不嵌套持有；
 * s_lock 与队列内部锁的获取顺序始终是「先 s_lock 再队列」，方向一致。
 */
#include "car_task.h"
#include "car_board.h"
#include "encoder.h"
#include "odometry.h"
#include "motion.h"
#include "pid.h"
#if CAR_MPU6050_ENABLE
#include "mpu6050.h"
#endif
#include "nav.h"

#include <math.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"

static const char *TAG = "car_task";

/* 遥测日志间隔（控制周期数）。25 × 20ms = 500ms */
#define TELEMETRY_DIV   25

/* 静止判定阈值：目标与实测都低于它就滑行停止，避免 PI 在静止时来回嗡鸣 */
#define RPM_TARGET_DEADBAND   2.0f
#define RPM_ACTUAL_DEADBAND   5.0f

/* ------------------------------------------------------------------------ */
/* 内部状态                                                                  */
/* ------------------------------------------------------------------------ */

static QueueHandle_t     s_queue = NULL;
static SemaphoreHandle_t s_lock  = NULL;   /* 保护 s_target / s_estop */
static TaskHandle_t      s_task  = NULL;

static car_cmd_t         s_target = { .kind = CAR_CMD_ACTION, .dir = CAR_STOP,
                                      .speed_pct = 0, .value = 0.0f };
static bool              s_estop  = false;

/* 以下只被控制任务自己读写，无需加锁 */
static int   s_cur_pct    = 0;      /* 闭环：斜坡后的速度幅值(%) */
static int   s_cur_l      = 0;      /* 开环：左轮斜坡后的速度请求(%) */
static int   s_cur_r      = 0;      /* 开环：右轮斜坡后的速度请求(%) */
static bool  s_use_motion = false;  /* 当前是否由位置环驱动 */
static float s_tgt_rpm[2] = { 0.0f, 0.0f };   /* 本周期下发的目标 RPM（仅用于遥测） */
static uint32_t s_stall_ms = 0;               /* 堵转 / 编码器失效计时 */
static uint32_t s_sign_ms  = 0;               /* 反馈方向反了（接线反）计时 */

/* 速度环 */
static pi_ctrl_t s_pi[2];
static bool      s_loop_enabled = (CAR_SPEED_LOOP_ENABLE != 0);
static bool      s_enc_ok       = false;
static bool      s_odom_ok      = false;
static bool      s_imu_ok       = false;   /* 陀螺仪可用（航向用它） */
static int       s_prev_sign[2] = { 0, 0 };

/* ------------------------------------------------------------------------ */
/* 航向来源                                                                  */
/* ------------------------------------------------------------------------ */

/** 位置环用的航向角（度，逆时针为正）
 *
 * 优先用陀螺仪：它测的是车身真实转动，不受轮子打滑影响。
 * 没有陀螺仪时退回编码器估算（打滑时会转不够，但至少能用）。 */
static float heading_for_motion(void)
{
#if CAR_MPU6050_ENABLE && CAR_USE_GYRO_HEADING
    if (s_imu_ok) {
        return mpu6050_get_yaw_deg();
    }
#endif
    return s_odom_ok ? odometry_get()->heading_deg : 0.0f;
}

/* ------------------------------------------------------------------------ */
/* 工具                                                                      */
/* ------------------------------------------------------------------------ */

/** 让 current 以每次 step 的步长逼近 target */
static int ramp_toward(int current, int target, int step)
{
    if (current < target) {
        current += step;
        if (current > target) {
            current = target;
        }
    } else if (current > target) {
        current -= step;
        if (current < target) {
            current = target;
        }
    }
    return current;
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

/**
 * 差速运动学：(v, ω) -> 左右轮目标转速
 *   左轮线速度 = v - ω·轮距/2
 *   右轮线速度 = v + ω·轮距/2
 */
static void vw_to_wheel_rpm(float v_mm_s, float w_dps, float *out_rpm_l, float *out_rpm_r)
{
    const float w_rad      = w_dps * (CAR_PI / 180.0f);
    const float half_track = CAR_TRACK_WIDTH_MM * 0.5f;

    const float v_l = v_mm_s - w_rad * half_track;
    const float v_r = v_mm_s + w_rad * half_track;

    const float mm_per_rev = CAR_PI * CAR_WHEEL_DIAMETER_MM;

    *out_rpm_l = v_l / mm_per_rev * 60.0f;
    *out_rpm_r = v_r / mm_per_rev * 60.0f;
}

/**
 * 单个轮子的速度环：给定目标 RPM，返回要输出的占空比（-100 ~ +100）
 */
static int speed_loop_wheel(int idx, encoder_id_t enc, float target_rpm, float dt_s)
{
    pi_ctrl_t  *pi     = &s_pi[idx];
    const float actual = encoder_get_rpm(enc);

    /* 目标与实测都接近 0：滑行停止。
     * 不这么做的话，静止时 PI 会为了"贴住 0"不断输出正负小占空比，电机嗡嗡响。 */
    if (fabsf(target_rpm) < RPM_TARGET_DEADBAND && fabsf(actual) < RPM_ACTUAL_DEADBAND) {
        pi_reset(pi);
        s_prev_sign[idx] = 0;
        return 0;
    }

    const int sign = (target_rpm > 0.0f) - (target_rpm < 0.0f);

    /* 换向：清积分。否则积分还朝旧方向顶着，换向瞬间会很冲 */
    if (sign != s_prev_sign[idx]) {
        pi_reset(pi);
        s_prev_sign[idx] = sign;
    }

    /* 前馈：带死区补偿（实测这台电机 50% 占空比以下不转）。
     *
     * 早先的版本是纯线性 rpm/300×100，而且 CAR_MAX_WHEEL_RPM 填错成 300
     * （实测应为 720），于是低速段前馈差了 20~30 个百分点，全靠 PI 积分硬扛，
     * 表现为「减速后要 2.6 秒才收敛」。现在前馈由 motor_rpm_to_duty_pct()
     * 统一给出，实测误差 <0.5%。 */
    const int ff = motor_rpm_to_duty_pct(target_rpm);

    const float corr = pi_update(pi, target_rpm, actual, dt_s);

    float duty = (float)ff + corr;
    if (duty >  100.0f) duty =  100.0f;
    if (duty < -100.0f) duty = -100.0f;

    return (int)duty;
}

/* ------------------------------------------------------------------------ */
/* 控制任务本体                                                              */
/* ------------------------------------------------------------------------ */

static void car_control_task(void *arg)
{
    const TickType_t period = pdMS_TO_TICKS(CAR_CONTROL_PERIOD_MS);
    const float      dt_s   = (float)CAR_CONTROL_PERIOD_MS / 1000.0f;
    TickType_t       last   = xTaskGetTickCount();
    uint32_t         tick   = 0;

    car_cmd_t cmd;
    car_cmd_t tgt;
    bool      estop;

    ESP_LOGI(TAG, "底盘控制任务启动：周期 %d ms / 斜坡 %d%% / %s / 栈 %d 字节",
             CAR_CONTROL_PERIOD_MS, CAR_RAMP_STEP_PCT,
             s_loop_enabled ? "闭环串级(位置环+速度环)" : "开环斜坡",
             CAR_TASK_STACK);

    while (1) {
        /* ================= 1) 取走队列中的指令，只认最后一条 ================ */
        car_cmd_t last_cmd;
        bool      have_cmd = false;

        while (xQueueReceive(s_queue, &cmd, 0) == pdTRUE) {
            lock();
            const bool blocked = s_estop;
            unlock();

            if (!blocked) {
                last_cmd = cmd;
                have_cmd = true;
            }
        }

        if (have_cmd) {
            if (last_cmd.kind == CAR_CMD_ACTION) {
                /* 速度指令会打断正在执行的位置指令 */
                motion_abort();
                motion_clear_result();   /* 顺带清掉上一条位置指令的终态 */
                s_use_motion = false;

                lock();
                s_target = last_cmd;
                unlock();
            } else if (s_odom_ok) {
                if (last_cmd.kind == CAR_CMD_MOVE_MM) {
                    motion_start_move(last_cmd.value, last_cmd.speed_pct);
                } else {
                    motion_start_turn(last_cmd.value, last_cmd.speed_pct);
                }
                s_use_motion = true;

                /* 同步一个等价的「动作」进 s_target，让 car_get_dir() 报告正确方向 */
                lock();
                s_target.kind      = CAR_CMD_ACTION;
                s_target.speed_pct = last_cmd.speed_pct;
                s_target.value     = 0.0f;
                s_target.dir       = (last_cmd.kind == CAR_CMD_MOVE_MM)
                                     ? ((last_cmd.value >= 0.0f) ? CAR_FORWARD : CAR_BACKWARD)
                                     : ((last_cmd.value >= 0.0f) ? CAR_SPIN_LEFT : CAR_SPIN_RIGHT);
                unlock();
            } else {
                ESP_LOGW(TAG, "位置指令被忽略：编码器/里程计不可用");
            }
        }

        /* ================= 2) 读取当前目标与急停状态 ======================== */
        lock();
        tgt   = s_target;
        estop = s_estop;
        unlock();

        /* ================= 3) 紧急刹车 ===================================== */
        if (estop) {
            /* AT8236 没有 STBY 脚：刹车靠 IN1=IN2=1（电机两端短接）。
             * 这里**只刹车、不调 motor_standby()** —— 拉低两路会变成滑行，
             * 等于把刚踩下的刹车松开，车会继续溜。 */
            car_brake();
            motion_abort();
            s_use_motion = false;
            s_cur_pct = 0;
            s_cur_l   = 0;
            s_cur_r   = 0;
            s_tgt_rpm[0] = s_tgt_rpm[1] = 0.0f;
            pi_reset(&s_pi[0]);
            pi_reset(&s_pi[1]);
            s_prev_sign[0] = 0;
            s_prev_sign[1] = 0;
            s_stall_ms     = 0;
            s_sign_ms      = 0;
            car_set_current_dir(CAR_STOP);

            vTaskDelayUntil(&last, period);
            continue;
        }

        /* ================= 4) 采样编码器 + 里程计 + 陀螺仪 ================= */
        if (s_enc_ok) {
            encoder_update(CAR_CONTROL_PERIOD_MS);
            if (s_odom_ok) {
                odometry_update(CAR_CONTROL_PERIOD_MS);
            }
        }
#if CAR_MPU6050_ENABLE
        if (s_imu_ok) {
            mpu6050_update(dt_s);
        }
#endif

        /* 位姿推算：路径规划用「走了多远 + 转了多少度」积分出场地坐标 */
        if (s_odom_ok) {
            nav_update(odometry_get()->dist_mm, heading_for_motion());
        }

        /* ================= 5) 输出 ========================================= */
        if (s_enc_ok && s_loop_enabled) {
            /* ---------- 闭环串级：位置环(可选) -> 差速运动学 -> 速度环 ---------- */
            float v_mm_s = 0.0f;
            float w_dps  = 0.0f;

            if (s_use_motion) {
                const odometry_t *od = odometry_get();

                /* 位置环输出的规划曲线本身已经平滑，不再叠加斜坡。
                 * 航向用 heading_for_motion()：有陀螺仪就用陀螺仪（不受打滑影响）。 */
                motion_update(od->dist_mm, heading_for_motion(), &v_mm_s, &w_dps);

                if (!motion_is_executing()) {
                    /* 到位 / 超时 / 中止 -> 收尾：切回速度模式并停车。
                     * 这里**刻意不清除终态**（DONE/TIMEOUT/ABORTED）：
                     * 否则调用者刚轮询到"不再 busy"，状态已被清成 IDLE，
                     * 根本读不出到底是到位了还是超时了。终态保留到下一条指令。 */
                    s_use_motion = false;
                    s_cur_pct    = 0;

                    lock();
                    s_target.kind      = CAR_CMD_ACTION;
                    s_target.dir       = CAR_STOP;
                    s_target.speed_pct = 0;
                    s_target.value     = 0.0f;
                    unlock();
                }
            } else {
                /* 速度指令：对速度幅值做斜坡，再由动作语义转成 (v, ω) */
                const int sp_resolved = (tgt.speed_pct <= 0) ? CAR_DEFAULT_SPEED_PCT
                                       : (tgt.speed_pct > 100 ? 100 : tgt.speed_pct);
                const int goal = (tgt.dir == CAR_STOP) ? 0 : sp_resolved;

                s_cur_pct = ramp_toward(s_cur_pct, goal, CAR_RAMP_STEP_PCT);
                motion_action_to_vw(tgt.dir, s_cur_pct, &v_mm_s, &w_dps);
            }

            vw_to_wheel_rpm(v_mm_s, w_dps, &s_tgt_rpm[0], &s_tgt_rpm[1]);

            const int out_l = speed_loop_wheel(0, ENCODER_LEFT,  s_tgt_rpm[0], dt_s);
            const int out_r = speed_loop_wheel(1, ENCODER_RIGHT, s_tgt_rpm[1], dt_s);

            car_set_wheel_output(out_l, out_r);

#if CAR_STALL_PROTECT_ENABLE
            /* ================= 堵转 / 编码器失效保护 =================
             * 占空比已经很高、编码器却报转速≈0 —— 要么编码器没接好，
             * 要么轮子卡死。两种都必须立刻停：
             * 前者会让速度环把占空比一路顶到 100%，接了电机就会全速冲出去；
             * 后者长时间大电流会烧电机/驱动。 */
            const bool stuck_l = (abs(out_l) > CAR_STALL_DUTY_PCT) &&
                                 (fabsf(encoder_get_rpm(ENCODER_LEFT))  < CAR_STALL_RPM);
            const bool stuck_r = (abs(out_r) > CAR_STALL_DUTY_PCT) &&
                                 (fabsf(encoder_get_rpm(ENCODER_RIGHT)) < CAR_STALL_RPM);

            if (stuck_l || stuck_r) {
                s_stall_ms += CAR_CONTROL_PERIOD_MS;

                if (s_stall_ms >= CAR_STALL_TRIP_MS) {
                    s_stall_ms = 0;

                    /* 复用急停闭锁：停车并闭锁，拒绝新指令 */
                    lock();
                    s_estop            = true;
                    s_target.kind      = CAR_CMD_ACTION;
                    s_target.dir       = CAR_STOP;
                    s_target.speed_pct = 0;
                    s_target.value     = 0.0f;
                    unlock();
                    motion_abort();

                    ESP_LOGE(TAG, "保护触发：%s占空比 %+d%%（门限 %d%%），实测却只有 %+d / %+d rpm"
                                  "（门限 %d rpm），持续 %d ms。已停车并闭锁。",
                             (stuck_l && stuck_r) ? "左右轮" : (stuck_l ? "左轮" : "右轮"),
                             (stuck_l && stuck_r) ? 0 : (stuck_l ? out_l : out_r),
                             CAR_STALL_DUTY_PCT,
                             (int)encoder_get_rpm(ENCODER_LEFT),
                             (int)encoder_get_rpm(ENCODER_RIGHT),
                             (int)CAR_STALL_RPM, (int)CAR_STALL_TRIP_MS);
                    ESP_LOGE(TAG, "两种可能，按这个顺序查：");
                    ESP_LOGE(TAG, "  ① 电机根本没转（轮子肉眼停着）-> 查 AT8236 的 VM 电压（必须 ≥5.5V）、"
                                  "电池是否掉压、GND 是否共地、电机线是否虚接；");
                    ESP_LOGE(TAG, "  ② 轮子在转但编码器没数 -> 查这一路编码器 VCC/GND 与 A/B 两根线。");
                    ESP_LOGE(TAG, "处理后调用 car_emergency_clear() 解除闭锁，"
                                  "或把 CAR_SELFTEST_ON_BOOT 改成 1 重新烧录跑逐轮自检。");

                    vTaskDelayUntil(&last, period);
                    continue;
                }
            } else {
                s_stall_ms = 0;
            }
#endif

#if CAR_SIGN_PROTECT_ENABLE
            /* ============ 反馈方向互斥保护（接线反了会正反馈跑飞） ============
             * 目标要正转（目标 RPM > 0），而编码器实测明显在倒转（< 0），
             * 说明这轮的「电机转向 ↔ 编码器计数方向」相反：速度环的负反馈
             * 变成了正反馈，占空比会被一路积到 100%，车原地打转。
             * 这里不等它跑飞，持续几百毫秒就直接停车闭锁。
             *
             * 【为什么要加"占空比也在涨"这个条件】
             * 换向、起步、位置环收尾的瞬间，轮子会靠惯性短暂反转 —— 那时
             * 实测确实和目标反号，但 PI 的输出并没有往错的方向顶，几轮就纠正了。
             * 只看符号会在这些正常过渡里误报（实测踩过：只差几十毫秒就闭锁）。
             * 真正的接线反了，占空比一定已经贴到接近满幅，而且持续不回落。 */
            const float rpm_l = encoder_get_rpm(ENCODER_LEFT);
            const float rpm_r = encoder_get_rpm(ENCODER_RIGHT);

            const bool sign_bad_l = (s_tgt_rpm[0] >  CAR_SIGN_MIN_RPM && rpm_l < -CAR_SIGN_MIN_RPM) ||
                                    (s_tgt_rpm[0] < -CAR_SIGN_MIN_RPM && rpm_l >  CAR_SIGN_MIN_RPM);
            const bool sign_bad_r = (s_tgt_rpm[1] >  CAR_SIGN_MIN_RPM && rpm_r < -CAR_SIGN_MIN_RPM) ||
                                    (s_tgt_rpm[1] < -CAR_SIGN_MIN_RPM && rpm_r >  CAR_SIGN_MIN_RPM);

            /* 占空比已经被顶到接近满幅，才说明是"正反馈在积"，而不是过渡态。
             * 按轮分别判断：左轮反号就看左轮自己的占空比，别被右轮带偏。 */
            const bool sat_l = fabsf((float)out_l) >= CAR_SIGN_MIN_DUTY_PCT;
            const bool sat_r = fabsf((float)out_r) >= CAR_SIGN_MIN_DUTY_PCT;

            const bool bad_l = sign_bad_l && sat_l;
            const bool bad_r = sign_bad_r && sat_r;

            if (bad_l || bad_r) {
                s_sign_ms += CAR_CONTROL_PERIOD_MS;

                if (s_sign_ms >= CAR_SIGN_TRIP_MS) {
                    s_sign_ms = 0;

                    lock();
                    s_estop            = true;
                    s_target.kind      = CAR_CMD_ACTION;
                    s_target.dir       = CAR_STOP;
                    s_target.speed_pct = 0;
                    s_target.value     = 0.0f;
                    unlock();
                    motion_abort();

                    ESP_LOGE(TAG, "接线保护：%s目标 %+d rpm，实测却是 %+d / %+d rpm"
                                  "（左/右），方向相反且占空比已顶到 %+d%% / %+d%%。"
                                  "电机线或编码器 A/B 接反了，闭环会正反馈跑飞，已停车并闭锁。",
                             (bad_l && bad_r) ? "左右轮" : (bad_l ? "左轮" : "右轮"),
                             (int)((bad_l && bad_r) ? s_tgt_rpm[0]
                                                    : (bad_l ? s_tgt_rpm[0] : s_tgt_rpm[1])),
                             (int)rpm_l, (int)rpm_r, out_l, out_r);
                    ESP_LOGE(TAG, "请把 car_board.h 的 CAR_SELFTEST_ON_BOOT 改成 1 重新烧录，"
                                  "自检会直接告诉你是哪一路反了、该改哪个宏。");

                    vTaskDelayUntil(&last, period);
                    continue;
                }
            } else {
                s_sign_ms = 0;
            }
#endif
        } else {
            /* ---------- 开环：动作语义 + 死区映射（原有逻辑） ---------- */
            int tgt_l = 0;
            int tgt_r = 0;

            car_dir_to_wheel_speeds(tgt.dir, tgt.speed_pct, &tgt_l, &tgt_r);

            s_cur_l = ramp_toward(s_cur_l, tgt_l, CAR_RAMP_STEP_PCT);
            s_cur_r = ramp_toward(s_cur_r, tgt_r, CAR_RAMP_STEP_PCT);

            car_set_wheel_speed(s_cur_l, s_cur_r);

            s_tgt_rpm[0] = s_tgt_rpm[1] = 0.0f;
        }

        /* ================= 6) 更新「当前动作」 ============================= */
        /* 位置指令期间 s_target 已被同步成等价动作（前进/后退/原地左转/右转），
         * 所以这里直接用 tgt.dir 就是正确的方向。 */
        car_set_current_dir(tgt.dir);

        /* ================= 7) 遥测 ========================================= */
        if (s_enc_ok && ((++tick % TELEMETRY_DIV) == 0)) {
            if (s_odom_ok) {
                const odometry_t *od = odometry_get();
                ESP_LOGI(TAG, "L %4d/%4d rpm ff%4d%% | R %4d/%4d rpm ff%4d%% | %5d mm %4d deg",
                         (int)s_tgt_rpm[0], (int)encoder_get_rpm(ENCODER_LEFT),
                         motor_get_output(MOTOR_LEFT),
                         (int)s_tgt_rpm[1], (int)encoder_get_rpm(ENCODER_RIGHT),
                         motor_get_output(MOTOR_RIGHT),
                         (int)od->dist_mm, (int)od->heading_deg);
            } else {
                ESP_LOGI(TAG, "L %4d/%4d rpm ff%4d%% | R %4d/%4d rpm ff%4d%%",
                         (int)s_tgt_rpm[0], (int)encoder_get_rpm(ENCODER_LEFT),
                         motor_get_output(MOTOR_LEFT),
                         (int)s_tgt_rpm[1], (int)encoder_get_rpm(ENCODER_RIGHT),
                         motor_get_output(MOTOR_RIGHT));
            }
        }

        /* ================= 8) 固定周期节拍 ================================= */
        vTaskDelayUntil(&last, period);
    }
}

/* ------------------------------------------------------------------------ */
/* 内部：把指令投进队列（统一做闭锁检查）                                    */
/* ------------------------------------------------------------------------ */

static esp_err_t post_cmd(const car_cmd_t *c)
{
    if (s_queue == NULL) {
        return ESP_ERR_INVALID_STATE;   /* 控制任务未启动 */
    }

    /* 加锁检查闭锁 + 入队，与 car_emergency_stop() 之间原子，
     * 不会出现「刚判完没闭锁、下一瞬间被闭锁」的竞态。 */
    lock();
    if (s_estop) {
        unlock();
        return ESP_ERR_INVALID_STATE;
    }
    const BaseType_t ok = xQueueSend(s_queue, c, 0);
    unlock();

    /* 等待 0 tick：发不进去立刻返回，绝不阻塞调用者 */
    return (ok == pdTRUE) ? ESP_OK : ESP_ERR_TIMEOUT;
}

/* ------------------------------------------------------------------------ */
/* 对外接口                                                                  */
/* ------------------------------------------------------------------------ */

esp_err_t car_task_start(void)
{
    if (s_task != NULL) {
        return ESP_OK;      /* 已启动，幂等 */
    }

    /* 速度环初始化 */
    for (int i = 0; i < 2; i++) {
        s_pi[i].kp           = CAR_SPEED_KP;
        s_pi[i].ki           = CAR_SPEED_KI;
        s_pi[i].integral     = 0.0f;
        s_pi[i].integral_max = CAR_SPEED_INTEGRAL_MAX;
        s_pi[i].out_min      = -CAR_SPEED_FF_DUTY_MAX;
        s_pi[i].out_max      =  CAR_SPEED_FF_DUTY_MAX;
        s_pi[i].enabled      = true;
        s_prev_sign[i]       = 0;
    }

    motion_init();

    /* 编码器 + 里程计：失败不影响启动，自动退回开环（位置环随之禁用） */
    if (encoder_init() == ESP_OK) {
        s_enc_ok = true;

        if (odometry_init() == ESP_OK) {
            s_odom_ok = true;
        } else {
            ESP_LOGW(TAG, "里程计不可用 -> 位置环禁用（速度环仍可用）");
        }
    } else {
        s_enc_ok       = false;
        s_loop_enabled = false;
        ESP_LOGW(TAG, "编码器不可用 -> 退回开环，位置环与速度环均禁用");
    }

#if CAR_MPU6050_ENABLE
    /* 陀螺仪：失败不影响启动，航向退回编码器估算（转向会因打滑偏小） */
    ESP_LOGW(TAG, "MPU6050 零偏标定中，请保持车体静止约 1 秒……");
    if (mpu6050_init() == ESP_OK) {
        s_imu_ok = true;
        ESP_LOGI(TAG, "航向来源：MPU6050 陀螺仪");
    } else {
        s_imu_ok = false;
        ESP_LOGW(TAG, "MPU6050 不可用 -> 航向退回编码器估算（原地转向会因打滑偏小）");
    }
#endif

    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        ESP_LOGE(TAG, "创建互斥锁失败");
        return ESP_ERR_NO_MEM;
    }

    s_queue = xQueueCreate(CAR_CMD_QUEUE_LEN, sizeof(car_cmd_t));
    if (s_queue == NULL) {
        ESP_LOGE(TAG, "创建指令队列失败");
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
        return ESP_ERR_NO_MEM;
    }

    if (xTaskCreate(car_control_task, "car_ctrl", CAR_TASK_STACK,
                    NULL, CAR_TASK_PRIO, &s_task) != pdPASS) {
        ESP_LOGE(TAG, "创建底盘控制任务失败");
        vQueueDelete(s_queue);
        vSemaphoreDelete(s_lock);
        s_queue = NULL;
        s_lock  = NULL;
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

esp_err_t car_post(car_dir_t dir, int speed_pct)
{
    if (s_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (dir < CAR_STOP || dir > CAR_SPIN_RIGHT) {
        dir = CAR_STOP;
    }
    if (speed_pct < 0) {
        speed_pct = 0;
    }
    if (speed_pct > 100) {
        speed_pct = 100;
    }

    const car_cmd_t c = {
        .kind      = CAR_CMD_ACTION,
        .dir       = dir,
        .speed_pct = speed_pct,
        .value     = 0.0f,
    };
    return post_cmd(&c);
}

esp_err_t car_post_move_mm(float mm, int speed_pct)
{
    if (s_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_odom_ok) {
        ESP_LOGW(TAG, "无法执行直线定位：编码器/里程计不可用（位置环需要位置反馈）");
        return ESP_ERR_INVALID_STATE;
    }

    const car_cmd_t c = {
        .kind      = CAR_CMD_MOVE_MM,
        .dir       = CAR_STOP,
        .speed_pct = speed_pct,
        .value     = mm,
    };

    const esp_err_t err = post_cmd(&c);
    if (err == ESP_OK) {
        /* 立刻标记 PENDING：这样调用者 post 之后马上查状态，
         * 也不会读到上一条指令遗留的 MOTION_DONE 而误判完成。 */
        motion_mark_pending();
    }
    return err;
}

esp_err_t car_post_turn_deg(float deg, int speed_pct)
{
    if (s_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_odom_ok) {
        ESP_LOGW(TAG, "无法执行转角定位：编码器/里程计不可用（位置环需要位置反馈）");
        return ESP_ERR_INVALID_STATE;
    }

    const car_cmd_t c = {
        .kind      = CAR_CMD_TURN_DEG,
        .dir       = CAR_STOP,
        .speed_pct = speed_pct,
        .value     = deg,
    };

    const esp_err_t err = post_cmd(&c);
    if (err == ESP_OK) {
        motion_mark_pending();
    }
    return err;
}

esp_err_t car_spin_left(float deg, int speed_pct)
{
    /* 逆时针为正 = 左转 */
    return car_post_turn_deg(fabsf(deg), speed_pct);
}

esp_err_t car_spin_right(float deg, int speed_pct)
{
    /* 顺时针为负 = 右转 */
    return car_post_turn_deg(-fabsf(deg), speed_pct);
}

esp_err_t car_u_turn(int speed_pct)
{
    /* 掉头 = 原地转 180 度，方向任意；这里默认向左（逆时针）转 */
    return car_post_turn_deg(180.0f, speed_pct);
}

bool car_motion_busy(void)
{
    return motion_is_active();
}

motion_state_t car_get_motion_state(void)
{
    return motion_get_state();
}

float car_get_heading_deg(void)
{
    return heading_for_motion();
}

bool car_using_gyro(void)
{
#if CAR_MPU6050_ENABLE && CAR_USE_GYRO_HEADING
    return s_imu_ok;
#else
    return false;
#endif
}

void car_abort_motion(void)
{
    motion_abort();
    (void)car_post(CAR_STOP, 0);
}

bool car_set_speed_loop(bool enable)
{
    if (enable && !s_enc_ok) {
        ESP_LOGW(TAG, "无法启用闭环：编码器不可用");
        return false;
    }

    s_loop_enabled = enable;
    pi_reset(&s_pi[0]);
    pi_reset(&s_pi[1]);

    ESP_LOGI(TAG, "控制模式切换为：%s",
             enable ? "闭环串级（位置环+速度环）" : "开环斜坡");
    return enable;
}

bool car_get_speed_loop(void)
{
    return s_loop_enabled && s_enc_ok;
}

car_dir_t car_task_get_current_dir(void)
{
    /* 直接复用 car.c 的状态，避免两份状态互相矛盾 */
    return car_get_dir();
}

void car_emergency_stop(void)
{
    if (s_lock == NULL) {
        ESP_LOGW(TAG, "紧急刹车无效：底盘控制任务尚未启动（请先调用 car_task_start）");
        return;
    }

    /* 清队列 + 置闭锁在同一把锁内完成，消除 TOCTOU：
     * 并发的 post_cmd() 要么排在清队列之前被丢弃，要么看到闭锁被拒绝。 */
    lock();

    if (s_queue != NULL) {
        car_cmd_t drop;
        while (xQueueReceive(s_queue, &drop, 0) == pdTRUE) {
            /* 清空队列 */
        }
    }

    s_estop            = true;
    s_target.kind      = CAR_CMD_ACTION;
    s_target.dir       = CAR_STOP;
    s_target.speed_pct = 0;
    s_target.value     = 0.0f;

    unlock();

    /* 中止位置环：控制任务下一周期会发现 motion 不活跃并收尾 */
    motion_abort();

    ESP_LOGW(TAG, "紧急刹车！实际刹车将在下个控制周期内完成（≤%d ms），此后闭锁",
             CAR_CONTROL_PERIOD_MS);
}

void car_emergency_clear(void)
{
    if (s_lock == NULL) {
        return;
    }

    lock();
    s_estop            = false;
    s_target.kind      = CAR_CMD_ACTION;
    s_target.dir       = CAR_STOP;    /* 清除残留目标，避免解除后突然窜出去 */
    s_target.speed_pct = 0;
    s_target.value     = 0.0f;
    unlock();

    motion_clear_result();

    ESP_LOGI(TAG, "紧急刹车已解除，恢复接收指令");
}
