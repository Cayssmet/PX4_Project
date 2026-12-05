/**
 * @file    link.h
 * @brief   树莓派通信链路（协议 v4：12 字节定长二进制帧）
 *
 * 文档：docs/protocols/CAR_RPI_PROTOCOL_v4.md
 *
 * 拓扑：树莓派(AP+TCP Server 192.168.50.1:5000) -> ESP32-C6(STA+TCP Client)
 *       -> UART1 -> ESP32-P4(本文件)
 *
 * C6 是纯字节透传，不解析协议；P4 这边负责帧同步、CRC 校验和业务分发。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/* 帧类型（协议 §4.1） */
#define FRAME_TYPE_UAV_POS        0x01
#define FRAME_TYPE_FIRE_POS       0x02
#define FRAME_TYPE_UAV_STATE      0x03
#define FRAME_TYPE_MISSION_START  0x10

#define MISSION_START_MAGIC       0x5A5A

/* 无人机状态码（协议 §4.4，对齐 MissionStatus.msg） */
#define UAV_STATE_IDLE            0
#define UAV_STATE_READY           1
#define UAV_STATE_TAKEOFF         2
#define UAV_STATE_PATROL          3
#define UAV_STATE_FIRE_APPROACH   4
#define UAV_STATE_FIRE_DESCEND    5
#define UAV_STATE_FIRE_DROP       6
#define UAV_STATE_RETURN_HOME     7
#define UAV_STATE_LANDING         8
#define UAV_STATE_DONE            9
#define UAV_STATE_ABORTED         10

typedef struct {
    bool     valid;
    float    x_dm;
    float    y_dm;
    float    odo_dm;        /* 累计航程，相邻点位移 > 0.3dm 才计入 */
    uint32_t frames;
} link_uav_pos_t;

typedef struct {
    bool  valid;
    float x_dm;
    float y_dm;
} link_fire_t;

typedef struct {
    bool     valid;
    uint8_t  state;
    uint8_t  mission_id;
    uint8_t  flags;
    uint32_t frames;
} link_uav_state_t;

/** 初始化 UART1 并启动接收任务。失败返回错误码（不 abort） */
esp_err_t link_start(void);

/** 取一次新火源（取走即消费）。同一火源 5 帧只算一次 */
bool link_take_fire(link_fire_t *out);

/** 看一眼最近一次火源坐标（不消费） */
bool link_peek_fire(link_fire_t *out);

void link_get_uav_pos(link_uav_pos_t *out);
void link_get_uav_state(link_uav_state_t *out);

/**
 * @brief 取无人机航迹（按时间从旧到新）
 * @param xy_dm 输出数组，每个点 2 个 float（x,y），单位 dm
 * @param max_pts 最多几个点
 * @return 实际点数
 */
int link_get_track(float *xy_dm, int max_pts);

/** 链路是否活着（LINK_TIMEOUT_MS 内收到过合法帧） */
bool link_is_alive(void);

uint32_t link_frame_count(void);   /* 收到的合法帧数 */
uint32_t link_error_count(void);   /* 校验失败/重同步次数 */

/**
 * @brief 上行 0x10 MISSION_START（连发 3 帧相同 seq，间隔 80ms）
 * @param mission_id 1..5
 */
esp_err_t link_send_mission_start(uint8_t mission_id);

/** 当前选中的任务号（按键选题 / 屏幕显示用），1..5 */
void    link_set_selected_mission(uint8_t id);
uint8_t link_get_selected_mission(void);

/** 用当前选中的任务号上行 MISSION_START */
esp_err_t link_send_selected_mission(void);
