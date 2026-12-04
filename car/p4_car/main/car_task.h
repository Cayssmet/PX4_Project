/**
 * @file    car_task.h
 * @brief   底盘控制任务 —— FreeRTOS 化的串级运动控制入口
 *
 * 架构：
 *
 *   任意任务（app_main / 遥控 / 避障 / 巡线 …）
 *        │  car_post() / car_post_move_mm() / car_post_turn_deg()
 *        │  ← 线程安全、非阻塞
 *        ▼
 *    [指令队列]  xQueue
 *        │
 *        ▼
 *   底盘控制任务（固定 20ms 周期，vTaskDelayUntil）
 *        │
 *        ├─ 位置环（外环）  motion.c     : 目标 mm/度 → 平方根速度规划 → (v, ω)
 *        │        ▲
 *        │        └── 位置反馈：里程计 odometry.c ← 编码器 encoder.c
 *        │
 *        ├─ 差速运动学                    : (v, ω) → 左右轮目标 RPM
 *        │
 *        └─ 速度环（内环）  pid.c         : 目标 RPM + 前馈 → PI → 占空比
 *                 ▲
 *                 └── 速度反馈：编码器实测 RPM
 *        ▼
 *   car_set_wheel_output() / car_set_wheel_speed()  →  LEDC PWM  →  AT8236
 *
 * 【为什么这样设计】
 * 1. 电机输出只由这一个任务产生（单写者），天然没有竞态。
 * 2. 位置环和速度环在同一任务里串行计算，不存在两个任务抢电机的问题，
 *    也不需要在两个环之间做任务间同步。
 * 3. 固定周期 vTaskDelayUntil 保证 20ms 严格节拍，不像 vTaskDelay 会累积漂移。
 * 4. 速度环闭环后，位置环拿到的速度执行是可信的；否则轮子打滑/电池掉压
 *    会直接污染定位精度。
 *
 * 【没有编码器时】位置环和速度环都不可用，自动退回「开环斜坡 + 动作语义」，
 * 小车仍能按时间开环跑，只是没有定位与调速精度。
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "car.h"
#include "motion.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 指令类型 */
typedef enum {
    CAR_CMD_ACTION = 0,   /**< 动作/速度指令：持续执行，直到下一条指令 */
    CAR_CMD_MOVE_MM,      /**< 直线定位：走指定距离后自动停 */
    CAR_CMD_TURN_DEG,     /**< 原地转角：转指定角度后自动停 */
} car_cmd_kind_t;

/** 一条底盘指令 */
typedef struct {
    car_cmd_kind_t kind;      /**< 指令类型，默认 0 = CAR_CMD_ACTION */
    car_dir_t      dir;       /**< CAR_CMD_ACTION 用：动作方向 */
    int            speed_pct; /**< 速度 0~100，传 0 表示用 car_board.h 的默认速度 */
    float          value;     /**< CAR_CMD_MOVE_MM: 毫米；CAR_CMD_TURN_DEG: 度 */
} car_cmd_t;

/**
 * @brief  创建指令队列并启动底盘控制任务
 * @return ESP_OK        成功
 *         ESP_ERR_NO_MEM 内存不足
 *
 * 必须先调用 car_init()。本函数幂等。
 * 内部会自动尝试初始化编码器与里程计；失败则自动退回开环。
 */
esp_err_t car_task_start(void);

/**
 * @brief  下发一条**动作/速度**指令（持续执行）
 * @param  dir        动作方向
 * @param  speed_pct  速度 0~100，传 0 用默认速度；负数按 0 处理
 * @return ESP_OK               已入队
 *         ESP_ERR_INVALID_STATE 控制任务未启动，或正处于急停闭锁
 *         ESP_ERR_TIMEOUT       队列已满（正常负载下不会发生）
 *
 * 本指令会**打断**正在执行的位置指令。
 */
esp_err_t car_post(car_dir_t dir, int speed_pct);

/**
 * @brief  下发一条**直线定位**指令
 * @param  mm        相对位移，mm；正=前进，负=后退
 * @param  speed_pct 巡航速度 0~100（0 = 默认速度）
 * @return ESP_OK               已入队
 *         ESP_ERR_INVALID_STATE 控制任务未启动 / 急停闭锁 / **编码器不可用**
 *                               （没有位置反馈就无法做定位）
 *         ESP_ERR_TIMEOUT       队列已满
 *
 * 到位后自动停车，状态可从 car_get_motion_state() 读到 MOTION_DONE。
 */
esp_err_t car_post_move_mm(float mm, int speed_pct);

/**
 * @brief  下发一条**原地转角**指令
 * @param  deg       相对角度，度；**正=逆时针=左转**，负=右转
 * @param  speed_pct 巡航角速度 0~100（0 = 默认速度）
 * @return 同 car_post_move_mm()
 */
esp_err_t car_post_turn_deg(float deg, int speed_pct);

/**
 * @brief  原地左转（逆时针）指定角度
 * @param  deg       转多少度，传正数（内部取绝对值）
 * @param  speed_pct 速度 0~100（0 = 默认）
 *
 * 等价于 car_post_turn_deg(+deg, ...)，只是语义更直白。
 */
esp_err_t car_spin_left(float deg, int speed_pct);

/**
 * @brief  原地右转（顺时针）指定角度
 * @param  deg       转多少度，传正数（内部取绝对值再取负）
 * @param  speed_pct 速度 0~100（0 = 默认）
 */
esp_err_t car_spin_right(float deg, int speed_pct);

/**
 * @brief  原地掉头（180°）
 * @param  speed_pct 速度 0~100（0 = 默认）
 */
esp_err_t car_u_turn(int speed_pct);

/**
 * @brief  读取位置指令的**终态**（DONE / TIMEOUT / ABORTED）
 *
 * 终态会一直保留到下一条指令下发，所以调用者可以放心地「先等到不 busy，
 * 再读状态」，不会读到被清掉的结果。
 */
motion_state_t car_get_motion_state(void);

/**
 * @brief  是否还有位置指令未结束（PENDING 或 MOVING）
 *
 * 典型用法（等一条位置指令跑完）：
 *     car_post_move_mm(300, 55);
 *     while (car_motion_busy()) { vTaskDelay(pdMS_TO_TICKS(20)); }
 *     if (car_get_motion_state() != MOTION_DONE) { ... 异常处理 ... }
 */
bool car_motion_busy(void);

/** @brief 中止当前位置指令，并立即切回「停止」 */
void car_abort_motion(void);

/**
 * @brief 读取位置环当前使用的航向角（度，逆时针为正）
 *
 * 有 MPU6050 时返回陀螺仪航向（车身真实转角），否则返回编码器估算的航向。
 * 测试代码要用它来报告「实际转了多少度」——直接用 odometry 的航向会在
 * 打滑时高估。
 */
float car_get_heading_deg(void);

/** @brief 是否正在用陀螺仪做航向（false 表示退回编码器估算） */
bool car_using_gyro(void);

/**
 * @brief  运行时切换「开环斜坡」/「闭环串级控制」
 * @return 切换后是否真的处于闭环
 *
 * 编码器不可用时返回 false 并保持开环（不会报错，没有编码器的小车也能跑）。
 */
bool car_set_speed_loop(bool enable);

/** @brief 查询当前是否闭环运行（闭环时位置环可用） */
bool car_get_speed_loop(void);

/**
 * @brief  读取控制任务最后下发的目标动作（线程安全）
 *
 * 数据源与 car_get_dir() 共用 car.c 内的 s_dir，不存在双源矛盾。
 */
car_dir_t car_task_get_current_dir(void);

/**
 * @brief  紧急刹车：立即切断输出，【不走速度斜坡】，并进入【闭锁状态】
 *
 * - 会丢弃队列里尚未执行的指令，并中止正在执行的位置指令；
 * - 真正的刹车由控制任务在**下一个控制周期内**执行（≤ CAR_CONTROL_PERIOD_MS）；
 * - 刹车后会**保持刹车**（AT8236 的 IN1=IN2=1 把电机两端短接），
 *   不会像 TB6612 那样再拉 STBY —— 那颗芯片本来就没有待机脚；
 * - 刹车后**闭锁**：car_post() / car_post_move_mm() / car_post_turn_deg()
 *   一律返回 ESP_ERR_INVALID_STATE，直到 car_emergency_clear()。
 * - car_task_start() 尚未调用时无效果，只打印警告。
 */
void car_emergency_stop(void);

/** @brief 解除紧急刹车闭锁，恢复接收指令 */
void car_emergency_clear(void);

#ifdef __cplusplus
}
#endif
