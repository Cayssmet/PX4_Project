/**
 * @file    motion.h
 * @brief   位置环 —— 直线定位与原地转角定位（给速度环做外环）
 *
 * 串级结构：
 *
 *   位置目标(mm / 度)
 *        │  平方根速度规划：v = min(巡航速度, sqrt(2·a·剩余距离))
 *        ▼
 *   目标 (v, ω)  ──►  差速运动学  ──►  左右轮目标 RPM
 *        │                                    │
 *        │                          速度环 PI  │
 *        ▼                                    ▼
 *   位置反馈(里程计)                     占空比 → AT8236
 *
 * 「平方根规划」的好处：减速段自动算好刹车距离，形成「加速-巡航-减速」曲线，
 * 到了目标点速度刚好接近 0，不会冲过头再倒回来（纯比例控制很容易过冲）。
 *
 * 位置环是**非阻塞**的：start 之后由底盘控制任务每周期调用 motion_update()
 * 推进。控制任务通过 motion_is_active() / motion_get_state() 判断何时收尾。
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "car.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 位置指令状态 */
typedef enum {
    MOTION_IDLE = 0,    /**< 当前没有位置指令 */
    MOTION_PENDING,     /**< 已入队、还没被控制任务取走（解决"读到上一条遗留结果"的竞态） */
    MOTION_MOVING,      /**< 正在执行 */
    MOTION_DONE,        /**< 已到位（容差内） */
    MOTION_TIMEOUT,     /**< 超时未到位（卡住/打滑/速度太小） */
    MOTION_ABORTED,     /**< 被中止（例如收到新的速度指令或急停） */
} motion_state_t;

/** @brief 初始化位置环（复位状态） */
esp_err_t motion_init(void);

/**
 * @brief  启动一条直线定位
 * @param  mm        相对位移，mm；正=前进，负=后退
 * @param  speed_pct 巡航速度百分比 0~100；传 0 用 car_board.h 的默认速度
 *
 * 位移是**相对启动时刻的位置**计算的，所以不需要先清零里程计。
 */
void motion_start_move(float mm, int speed_pct);

/**
 * @brief  启动一条原地转角定位
 * @param  deg       相对角度，度；**正=逆时针=左转**，负=右转
 * @param  speed_pct 巡航角速度百分比 0~100
 */
void motion_start_turn(float deg, int speed_pct);

/**
 * @brief  推进位置环（由底盘控制任务每周期调用）
 * @param  dist_mm     当前车体累计位移（odometry_get()->dist_mm）
 * @param  heading_deg 当前航向角（odometry_get()->heading_deg）
 * @param  out_v_mm_s  输出：本周期目标线速度 mm/s
 * @param  out_w_dps   输出：本周期目标角速度 度/秒（逆时针为正）
 *
 * 指令不在执行中时，两个输出都会被置 0。
 */
void motion_update(float dist_mm, float heading_deg,
                   float *out_v_mm_s, float *out_w_dps);

/**
 * @brief  把「动作 + 速度百分比」翻译成 (v, ω) 目标
 * @param  dir        动作
 * @param  speed_pct  速度 0~100（传 0 视为停止）
 * @param  out_v_mm_s 输出：目标线速度 mm/s
 * @param  out_w_dps  输出：目标角速度 度/秒
 *
 * 闭环路径用它统一表达「动作」：前进/后退 → 只有 v；
 * 差速转向 → v 与 ω 各取一半；原地旋转 → 只有 ω。
 */
void motion_action_to_vw(car_dir_t dir, int speed_pct,
                         float *out_v_mm_s, float *out_w_dps);

/** @brief 中止当前位置指令（若正在执行则状态变为 MOTION_ABORTED） */
void motion_abort(void);

/** @brief 清除「已到位/超时/中止」这类终态，回到 MOTION_IDLE */
void motion_clear_result(void);

/** @brief 读取状态 */
motion_state_t motion_get_state(void);

/**
 * @brief  标记「已有一条位置指令在途中」
 *
 * 由 car_post_move_mm() / car_post_turn_deg() 在**成功入队后立刻**调用。
 *
 * 为什么需要它：位置指令是异步的，post 之后控制任务要等下一个周期才取走。
 * 如果没有这个中间态，调用者 post 完立刻查状态，会读到**上一条指令遗留的
 * MOTION_DONE**，误以为新指令已经完成。
 * 有了 PENDING，调用者只要「等到不再 busy」就一定是自己那条指令跑完了。
 */
void motion_mark_pending(void);

/**
 * @brief  是否还有位置指令未结束
 * @return true = PENDING 或 MOVING（调用者可用它做「等这条跑完」的循环）
 */
bool motion_is_active(void);

/**
 * @brief  是否正在由位置环推进（仅 MOVING）
 *
 * 控制任务内部用它判断收尾；调用者一般用 motion_is_active()。
 */
bool motion_is_executing(void);

/** @brief 100% 速度请求对应的最大线速度（mm/s） */
float motion_max_linear_mm_s(void);

/** @brief 100% 转向请求对应的最大角速度（度/秒） */
float motion_max_turn_rate_dps(void);

#ifdef __cplusplus
}
#endif
