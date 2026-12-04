/**
 * @file    nav_map.h
 * @brief   赛题场地图 —— 街区判定与安全边界
 *
 * 场地：48dm × 40dm（每格 1dm = 10cm），左下角为原点 (0,0)，y 轴向上。
 *
 * 车体投影 2.5dm × 3.5dm，旋转时占用的是**外接圆**（半径约 2.15dm）。
 * 所以判断「车能不能停在某点」时，用外接圆半径去膨胀街区：
 * 只要车心离街区 ≥ 外接圆半径，那么无论车头朝哪，车体都不会压到街区。
 *
 * 这样处理的好处：规划时把车当成**质点**，不用管朝向，
 * 得到的路径天然满足「任何姿态都不压线」。
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NAV_FIELD_W_DM      48.0f
#define NAV_FIELD_H_DM      40.0f

/* 搜索网格：1dm 一格。节点 (i,j) 的坐标就是 (i, j) dm。 */
#define NAV_GRID_NX         (49)        /* 0..48 */
#define NAV_GRID_NY         (41)        /* 0..40 */

/**
 * @brief 初始化地图（计算膨胀后的可通行网格）
 */
void nav_map_init(void);

/**
 * @brief 车心能否停在该点（已经考虑了膨胀）
 * @param  x_dm 场地 x 坐标（dm）
 * @param  y_dm 场地 y 坐标（dm）
 */
bool nav_map_point_free(float x_dm, float y_dm);

/**
 * @brief 两控制点之间的直线段是否全程可通行（用于路径平滑）
 */
bool nav_map_segment_free(float x0_dm, float y0_dm, float x1_dm, float y1_dm);

/**
 * @brief 膨胀半径（dm），车心离街区/场边至少这么远
 */
float nav_map_inflate_dm(void);

/**
 * @brief 取街区矩形数据（给屏幕画图用）
 * @param out_count 输出街区个数
 * @return 指向 {x0,y0,x1,y1} × N 的连续数组（单位 dm，只读）
 */
const float *nav_map_blocks(int *out_count);

#ifdef __cplusplus
}
#endif
