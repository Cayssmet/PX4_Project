/**
 * @file    link.h
 * @brief   与 ESP32-C6 的串口链路：收火源坐标 / 判链路是否活着
 *
 * 分工：C6 负责 WiFi（SoftAP）+ 收 UDP，把数据原样转发到串口；
 *       P4 这边只做文本行解析，不跑 TCP/IP 栈。
 *
 * 收到的坐标不会自动去执行，由上层任务调 link_take_fire() 取走再决定怎么走。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float x_dm;
    float y_dm;
} link_fire_t;

/** 初始化 UART 并启动接收任务（优先级 4，低于控制任务的 6） */
void link_start(void);

/**
 * @brief 取一次新收到的火源坐标（取走后标记为已消费）
 * @return true = 这次拿到了新坐标；false = 没有新的
 */
bool link_take_fire(link_fire_t *out);

/** 看一眼最近一次收到的火源坐标（不消费）。返回 false 表示还没收到过 */
bool link_peek_fire(link_fire_t *out);

/** 链路是否活着（LINK_TIMEOUT_MS 内收到过任何一行） */
bool link_is_alive(void);

/** 累计收到的完整行数，用来判断是不是一个字节都没进来 */
uint32_t link_line_count(void);
