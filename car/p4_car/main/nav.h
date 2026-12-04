/**
 * @file    nav.h
 * @brief   航点规划 + 位姿推算 + 路径执行
 *
 * 分工：
 *   nav_map.c   只管「哪里不能去」
 *   nav.c       只管「怎么去」：A* 找路 -> 拉直 -> 变成「转向 + 直行」序列
 *
 * 位姿（x, y, θ）靠里程计 + 陀螺仪推算：编码器给走过多少，陀螺仪给转了多
 * 少度，两者积分就是当前位置。没有绝对定位，所以长时间跑会有累积误差；
 * 单个任务（去火源、回家）也就几十秒，误差在可接受范围。
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 位姿：场地坐标（dm）+ 航向（度，从 +x 轴逆时针为正，90 = 朝 +y） */
typedef struct {
    float x_dm;
    float y_dm;
    float heading_deg;
} nav_pose_t;

/** 初始化地图与位姿（用 car_board.h 里的起点） */
void nav_init(void);

/** 手动重置位姿（比如把车摆到已知位置后） */
void nav_reset_pose(float x_dm, float y_dm, float heading_deg);

/** 读取当前位姿 */
void nav_get_pose(nav_pose_t *out);

/**
 * @brief 位姿推算，由控制任务每周期调用
 * @param dist_mm     里程计累计行程（mm）
 * @param heading_deg 陀螺仪累计航向（度）
 */
void nav_update(float dist_mm, float heading_deg);

/**
 * @brief 规划一条从 (x0,y0) 到 (x1,y1) 的路径（只规划，不执行）
 * @param out_pts  输出航点数组，每个元素是 2 个 float（x, y），单位 dm
 * @param max_pts  数组最多能放几个点
 * @return 航点数；<=0 表示不可达
 *
 * 用途：赛题要求「展示规划的巡逻航线图」，可以直接拿它画。
 */
int nav_plan(float x0_dm, float y0_dm, float x1_dm, float y1_dm,
             float *out_pts, int max_pts);

/**
 * @brief 取**当前正在执行**的路径航点（给屏幕画航线用）
 * @param out_pts 输出，每个航点 2 个 float（x, y），单位 dm
 * @param max_pts 数组最多放几个航点
 * @return 航点数；0 = 当前没有路径（空闲或已到达）
 */
int nav_get_path(float *out_pts, int max_pts);

/**
 * @brief 走到指定点（阻塞执行，直到到达或失败）
 */
esp_err_t nav_goto(float x_dm, float y_dm);

/**
 * @brief 前往火源并瞄准
 *
 * 火源点在街区内部，车不能开进去。做法：绕火源一圈找**离火源最近的合法
 * 停车点**（车心离街区 ≥ 外接圆半径），走到那里，再把车头转向火源。
 *
 * @param  fire_x_dm 火源 x（dm）
 * @param  fire_y_dm 火源 y（dm）
 * @param  out_dist_dm 输出：最终停车点到火源的距离（dm）
 */
esp_err_t nav_approach_and_aim(float fire_x_dm, float fire_y_dm, float *out_dist_dm);

/** @brief 返回起点 */
esp_err_t nav_return_home(void);

/** @brief 取消当前动作（配合急停） */
void nav_abort(void);

#ifdef __cplusplus
}
#endif
