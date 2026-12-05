/**
 * @file    main.c
 * @brief   WT9932P4-TINY 智能小车 —— 程序入口
 *
 * 分层（自下而上）：
 *   car_board.h   接线与参数（唯一需要按硬件改的文件）
 *   motor.c       单个轮子：-100 ~ +100
 *   encoder.c     编码器：PCNT 硬解，出 RPM / 里程
 *   odometry.c    里程计：两轮增量 -> 位移 / 航向
 *   pid.c         PI 控制器
 *   car.c         底盘：动作语义（前进/左转…）+ 互斥保护
 *   motion.c      位置环：直线定位 / 转角定位
 *   car_task.c    控制任务：队列 + 20ms 固定周期 + 速度环
 *   status_led.c  状态灯
 *   main.c        你的业务逻辑（下面就是）
 */
#include <stdio.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"

#include "car_board.h"
#include "car.h"
#include "car_task.h"
#include "encoder.h"
#include "lcd.h"
#include "lcd_ui.h"
#include "link.h"
#include "motion.h"
#include "motor.h"
#include "nav.h"
#include "odometry.h"
#include "pidtune.h"
#include "selftest.h"
#include "status_led.h"

static const char *TAG = "car_main";

/* ========================================================================= */
/* 转向测试参数                                                              */
/* ========================================================================= */
/* 依次执行：原地左转 90° -> 停 -> 原地右转 90° -> 停 -> 原地掉头 180° -> 停
 * 用途：验证转角定位精度（转 90° 实际转了多少）、转向对称性、掉头是否回到原朝向。 */
#define TURN_ANGLE_DEG      90.0f   /* 左转/右转的角度 */
#define TURN_SPEED          5      /* 转向速度 %（降低速度，减小停止时的惯性过冲） */
#define TURN_PAUSE_MS       1500    /* 每个动作之间停多久（方便观察） */
#define TURN_REPEAT         1       /* 1 = 循环跑；0 = 只跑一轮 */

/* ------------------------------------------------------------------------ */
/* 转向测试：左转 -> 右转 -> 掉头                                            */
/* ------------------------------------------------------------------------ */

/** 等一条位置指令跑完，打印实际转过的角度 */
static bool wait_turn_done(const char *label, float start_heading, float enc_start,
                           float target_deg)
{
    while (car_motion_busy()) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    const motion_state_t st = car_get_motion_state();
    /* 控制环使用的航向源（有陀螺仪就是陀螺仪）：这里是「车身真实转角」 */
    const float gyro_deg = car_get_heading_deg() - start_heading;

    /* 编码器估算的本步转角 = 本步结束时的累计航向 - 本步开始时的累计航向。
     * 打滑时编码器会偏大，所以拿来和陀螺仪对照。 */
    const float enc_deg = odometry_get()->heading_deg - enc_start;

    /* 目标角度由调用方给出（左转 +90、右转 −90、掉头 +180），这里不再靠文字猜方向 */
    ESP_LOGI(TAG, "  [陀螺仪] %s 实际转角 %+.2f 度（目标 %+.1f）",
             label, (double)gyro_deg, (double)target_deg);
    ESP_LOGI(TAG, "  [编码器] 本步估算 %+.2f 度，比陀螺仪多 %+.2f 度（轮子打滑量，仅供参考）",
             (double)enc_deg, (double)(enc_deg - gyro_deg));

    if (st != MOTION_DONE) {
        ESP_LOGW(TAG, "  %s 没走完，状态=%d", label, (int)st);
    }

    car_abort_motion();
    return st == MOTION_DONE;
}

/** 等一会（动作之间的间隔） */
static void pause_between(const char *what)
{
    ESP_LOGI(TAG, "  等待 %d ms 后 %s", TURN_PAUSE_MS, what);
    vTaskDelay(pdMS_TO_TICKS(TURN_PAUSE_MS));
}

#if !LINK_ENABLE && NAV_DEMO_ENABLE
/* ========================================================================= */
/* 固定坐标路线测试                                                          */
/* ========================================================================= */
/* 不接无人机、不接激光笔，先用一组写死的坐标验证「规划 + 走位」是否正常。
 * 这些点全部落在自由走廊里（车心离街区都 ≥ 膨胀半径 2.25dm）：
 *
 *   (13,5) 起点 -> (13,8) -> (3,8) -> (3,23) -> (17,23) -> (17,8) -> (13,5)
 *
 * 走完是一个回字形的闭环，包含 90°/180° 转向和各方向长距离直行，
 * 能同时暴露「转向不准」「里程不准」「规划失败」三类问题。 */
static const float s_test_route[][2] = {
    { 13.0f,  8.0f },       /* 先向前 3dm */
    {  3.0f,  8.0f },       /* 向左贴左边走廊 */
    {  3.0f, 23.0f },       /* 沿左边走廊上行到中间横廊 */
    { 17.0f, 23.0f },       /* 横穿到街区①右侧的竖廊 */
    { 17.0f,  8.0f },       /* 下行回底部 */
    { NAV_START_X_DM, NAV_START_Y_DM },   /* 回起点 */
};

#define NAV_TEST_ROUTE_N  (int)(sizeof(s_test_route) / sizeof(s_test_route[0]))

static void nav_test_task(void *arg)
{
    (void)arg;

    /* 等控制任务稳定、陀螺仪标定完 */
    vTaskDelay(pdMS_TO_TICKS(3000));

    nav_pose_t p;

    nav_get_pose(&p);
    ESP_LOGW(TAG, "==============================================");
    ESP_LOGW(TAG, " 固定坐标路线测试开始");
    ESP_LOGW(TAG, " 当前位姿 (%.2f, %.2f) 航向 %.1f 度",
             (double)p.x_dm, (double)p.y_dm, (double)p.heading_deg);
    ESP_LOGW(TAG, " 闭环=%d  里程计=%d",
             (int)car_get_speed_loop(), (int)(odometry_get() != NULL));
    ESP_LOGW(TAG, "==============================================");

    for (int i = 0; i < NAV_TEST_ROUTE_N; i++) {
        const float tx = s_test_route[i][0];
        const float ty = s_test_route[i][1];

        nav_get_pose(&p);
        ESP_LOGW(TAG, "---- 第 %d/%d 段：(%0.1f,%0.1f) -> (%0.1f,%0.1f) ----",
                 i + 1, NAV_TEST_ROUTE_N,
                 (double)p.x_dm, (double)p.y_dm, (double)tx, (double)ty);

        const esp_err_t e = nav_goto(tx, ty);

        nav_get_pose(&p);
        ESP_LOGW(TAG, "---- 结果 %s，位姿 (%.2f, %.2f) 航向 %.1f ----",
                 esp_err_to_name(e), (double)p.x_dm, (double)p.y_dm,
                 (double)p.heading_deg);

        vTaskDelay(pdMS_TO_TICKS(800));
    }

    ESP_LOGW(TAG, "==============================================");
    ESP_LOGW(TAG, " 路线测试结束");
    ESP_LOGW(TAG, "==============================================");

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
#endif  /* !LINK_ENABLE && NAV_DEMO_ENABLE */

/* ========================================================================= */
/* 正式任务：收到树莓派发来的火源坐标就去照射                                */
/* ========================================================================= */
/* 链路：树莓派(TCP Server) --WiFi--> ESP32-C6 --UART--> P4（link.c 解 12B 帧）
 * 下行 0x01 无人机坐标 / 0x02 火源 / 0x03 状态，上行 0x10 一键启动。
 * 激光笔开关还没接，留了 TODO。 */
#if LINK_ENABLE
static void mission_task(void *arg)
{
    (void)arg;

    /* 等控制任务起来、陀螺仪零偏标定完（上电要静止约 1 秒） */
    vTaskDelay(pdMS_TO_TICKS(3000));

    ESP_LOGI(TAG, "任务线程就绪，等待 0x02 火源帧");

    for (;;) {
        link_fire_t f;
        if (link_take_fire(&f)) {
            ESP_LOGW(TAG, "收到火源 (%.1f, %.1f) dm，开始前往",
                     (double)f.x_dm, (double)f.y_dm);

            float dist = 0.0f;
            const esp_err_t e = nav_approach_and_aim(f.x_dm, f.y_dm, &dist);

            if (e == ESP_OK) {
                ESP_LOGW(TAG, "已到照射位，距火源 %.2f dm", (double)dist);
                /* TODO: 激光开 -> 停留 -> 关 -> nav_return_home() */
            } else {
                ESP_LOGE(TAG, "前往火源失败：%s", esp_err_to_name(e));
                status_led_set_state(LED_STATE_ERROR);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* 串口控制台：敲 1~6 再回车 = 上行一帧 MISSION_START（协议 §7.4 免按键联调） */
static void console_cmd_task(void *arg)
{
    (void)arg;
    for (;;) {
        const int c = fgetc(stdin);
        if (c == EOF) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (c >= '1' && c <= '6') {
            link_set_selected_mission((uint8_t)(c - '0'));
            link_send_mission_start((uint8_t)(c - '0'));
        }
    }
}

/* 一键启动按键（板载 BOOT 键）：短按切换题号，长按 0.8 秒发送 MISSION_START */
static void key_task(void *arg)
{
    (void)arg;

#if LINK_KEY_ENABLE
    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << LINK_KEY_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    ESP_LOGI(TAG, "BOOT 键就绪：短按选题，长按 0.8s 发送（当前 M%d）",
             link_get_selected_mission());

    bool       down = false;
    bool       fired = false;          /* 本次按下已经发过帧，松手时不再切换 */
    TickType_t t_press = 0;

    for (;;) {
        const bool       pressed = (gpio_get_level(LINK_KEY_GPIO) == 0);   /* 按下为低 */
        const TickType_t now = xTaskGetTickCount();

        if (pressed && !down) {
            down = true;
            fired = false;
            t_press = now;
        } else if (pressed && down && !fired &&
                   ((now - t_press) * portTICK_PERIOD_MS >= 800U)) {
            fired = true;
            ESP_LOGW(TAG, "长按确认 -> 上行 MISSION_START id=%d",
                     link_get_selected_mission());
            link_send_selected_mission();
        } else if (!pressed && down) {
            down = false;
            if (!fired) {
                uint8_t m = (uint8_t)(link_get_selected_mission() + 1);
                if (m > 5) {
                    m = 1;
                }
                link_set_selected_mission(m);
                ESP_LOGW(TAG, "短按选题 -> M%d", m);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
#else
    vTaskDelete(NULL);
#endif
}
#endif  /* LINK_ENABLE */

static void run_turn_test(void)
{
    ESP_LOGI(TAG, "==============================================");
    ESP_LOGI(TAG, " 转向测试：左转 %.0f° -> 右转 %.0f° -> 掉头 180°",
             (double)TURN_ANGLE_DEG, (double)TURN_ANGLE_DEG);
    ESP_LOGI(TAG, " 速度 %d%%，每个动作间隔 %d ms", TURN_SPEED, TURN_PAUSE_MS);
    ESP_LOGI(TAG, " 航向来源：%s", car_using_gyro() ? "MPU6050 陀螺仪" : "编码器估算");
    ESP_LOGI(TAG, "==============================================");

    odometry_reset_pose();
    vTaskDelay(pdMS_TO_TICKS(300));

    /* ---- 1) 原地左转 ---- */
    status_led_set_state(LED_STATE_RUNNING);
    float h0 = car_get_heading_deg();
    float e0 = odometry_get()->heading_deg;
    if (car_spin_left(TURN_ANGLE_DEG, TURN_SPEED) != ESP_OK) {
        ESP_LOGE(TAG, "左转指令下发失败");
        status_led_set_state(LED_STATE_ERROR);
        return;
    }
    wait_turn_done("左转", h0, e0, +TURN_ANGLE_DEG);
    pause_between("右转");

    /* ---- 2) 原地右转（转回原朝向）---- */
    status_led_set_state(LED_STATE_RUNNING);
    h0 = car_get_heading_deg();
    e0 = odometry_get()->heading_deg;
    if (car_spin_right(TURN_ANGLE_DEG, TURN_SPEED) != ESP_OK) {
        ESP_LOGE(TAG, "右转指令下发失败");
        status_led_set_state(LED_STATE_ERROR);
        return;
    }
    wait_turn_done("右转", h0, e0, -TURN_ANGLE_DEG);
    pause_between("掉头");

    /* ---- 3) 原地掉头 180° ---- */
    status_led_set_state(LED_STATE_RUNNING);
    h0 = car_get_heading_deg();
    e0 = odometry_get()->heading_deg;
    const esp_err_t uerr = car_u_turn(TURN_SPEED);
    if (uerr != ESP_OK) {
        ESP_LOGE(TAG, "掉头指令下发失败");
        status_led_set_state(LED_STATE_ERROR);
        return;
    }
    wait_turn_done("掉头", h0, e0, +180.0f);

    /* ---- 汇总 ---- */
    ESP_LOGI(TAG, "----------------------------------------------");
    ESP_LOGI(TAG, " 一轮结束，累计航向 %+.1f 度（掉头后应为 ±180）",
             (double)car_get_heading_deg());
    ESP_LOGI(TAG, "----------------------------------------------");

    status_led_set_state(LED_STATE_IDLE);
    vTaskDelay(pdMS_TO_TICKS(1000));
}

/* ------------------------------------------------------------------------ */
/* 没有编码器时的降级演示：只能按时间开环跑                                   */
/* ------------------------------------------------------------------------ */
static void open_loop_demo(void)
{
    /* 前进、停、原地左转、停、前进、停、原地右转、停 */
    static const int seq_dir[8] = {
        CAR_FORWARD, CAR_STOP, CAR_SPIN_LEFT, CAR_STOP,
        CAR_FORWARD, CAR_STOP, CAR_SPIN_RIGHT, CAR_STOP,
    };

    ESP_LOGW(TAG, "进入开环演示（没有位置环/速度环，只按时间跑）");

    while (1) {
        for (int i = 0; i < 8; i++) {
            const int d = seq_dir[i];
            status_led_set_state((d == CAR_STOP) ? LED_STATE_STOPPED : LED_STATE_RUNNING);
            (void)car_post((car_dir_t)d, 55);
            vTaskDelay(pdMS_TO_TICKS(1200));
        }
        status_led_set_state(LED_STATE_IDLE);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

/* ========================================================================= */

void app_main(void)
{
    ESP_LOGI(TAG, "==============================================");
    ESP_LOGI(TAG, "  WT9932P4-TINY 智能小车启动");
    ESP_LOGI(TAG, "==============================================");

    /* 状态灯先跑（它坏了不该让整车 abort） */
    if (status_led_init() != ESP_OK) {
        ESP_LOGW(TAG, "状态灯初始化失败，继续运行");
    }
    status_led_set_state(LED_STATE_IDLE);

    /* ---- 屏幕（ST7789V，接线见 car_board.h 第 16 节）-----------------------
     * 放在最前面：屏点不亮就先解决屏，别和车的行为混在一起排查。
     * LCD_TEST_MODE=1 时会阻塞约 6 秒跑自检图案，然后定格，之后流程照常走。 */
#if LCD_ENABLE
    if (lcd_init() == ESP_OK) {
#if LCD_TEST_MODE
        lcd_test_run();
#endif
    } else {
        ESP_LOGE(TAG, "屏幕初始化失败，继续运行（不影响车）");
    }
#endif

    /* ---- 排查 / 调参模式（开关都在 car_board.h 第 14、15 节）--------------
     *   CAR_ENCODER_MONITOR=1  只读编码器，手转轮子看有没有数（优先级最高）
     *   CAR_SELFTEST_ON_BOOT=1 逐轮驱动电机 + 读编码器，判断哪一路接反
     *   CAR_PID_TUNE_MODE=1    两轮持续转动 + VOFA+ 波形，用来调速度环 PID
     */
#if CAR_ENCODER_MONITOR
    selftest_encoder_monitor();     /* 不返回 */
#elif CAR_GYRO_TEST_MODE
    selftest_gyro_monitor();        /* 不返回 */
#elif CAR_SELFTEST_ON_BOOT
    if (motor_init() != ESP_OK) {
        ESP_LOGE(TAG, "电机引脚未配置，无法自检");
        while (1) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    (void)encoder_init();
    selftest_run();                 /* 不返回 */
#elif CAR_PID_TUNE_MODE
    pidtune_run();                  /* 不返回 */
#endif

    /* ---- 正常模式 ---- */
    const esp_err_t err = car_init();
    if (err == ESP_ERR_INVALID_STATE) {
        status_led_set_state(LED_STATE_UNCONFIGURED);
        ESP_LOGW(TAG, "电机引脚没配置，请改 car_board.h 第 3 节");
        while (1) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(car_task_start());

    if (!car_get_speed_loop()) {
        open_loop_demo();           /* 不返回 */
    }

    ESP_LOGI(TAG, "闭环就绪");

    /* ---- 路径规划 ---- */
    nav_init();                     /* 建地图 + 置起点位姿，必须在控制任务跑起来之后 */

    /* 屏幕界面：地图 + 航线 + 车位姿。跑在独立任务里（优先级 2，不抢控制环） */
#if LCD_ENABLE && !LCD_TEST_MODE
    lcd_ui_start();
#endif

#if LINK_ENABLE
    /* ---- 正式任务：等树莓派的 12 字节帧（C6 透传过来）----
     * 和 NAV_DEMO_ENABLE 互斥：链路模式跑真活，不跑固定路线。 */
    if (link_start() != ESP_OK) {
        ESP_LOGE(TAG, "链路初始化失败");
    }
    xTaskCreate(mission_task, "mission", 6144, NULL, 5, NULL);
    xTaskCreate(console_cmd_task, "console", 3072, NULL, 3, NULL);
    xTaskCreate(key_task, "key", 2048, NULL, 3, NULL);
    ESP_LOGW(TAG, "链路模式：等待树莓派 0x02 火源帧；串口敲 1~6 回车 = 一键启动");
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#elif NAV_DEMO_ENABLE
    /* 固定坐标路线测试：跑在独立任务里，给它 8KB 栈
     * （app_main 默认栈只有 3.5KB，nav 里 A* 和大量浮点打印容易撑爆） */
    xTaskCreate(nav_test_task, "nav_test", 8192, NULL, 5, NULL);

    /* 路径测试要独占运动控制：如果这里再跑转向测试，两个任务会同时
     * 往指令队列里塞「转向」和「直行」，互相打断，车会乱走。 */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#endif

    do {
        run_turn_test();
    } while (TURN_REPEAT);

    ESP_LOGI(TAG, "测试结束，停在这里");
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
