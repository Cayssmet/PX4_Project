/**
 * @file    nav_map.c
 * @brief   场地街区数据 + 膨胀判定
 *
 * 街区坐标来自赛题场地图（单位 dm，左下角为原点）：
 *   ① (6,11)-(14,20)   ② (20,11)-(31,20)   ③ (37,5)-(45,20)
 *   ④ (6,26)-(17,35)   ⑤ (23,26)-(31,35)   ⑥ (37,26)-(45,35)
 *
 * 注意 ③ 的 y 从 5 开始（比别的街区更靠下），所以右侧那条窄道在 y<5 才通。
 */
#include "nav_map.h"
#include "car_board.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"

/* 街区矩形：x0, y0, x1, y1（dm） */
static const float s_block[6][4] = {
    {  6.0f, 11.0f, 14.0f, 20.0f },
    { 20.0f, 11.0f, 31.0f, 20.0f },
    { 37.0f,  5.0f, 45.0f, 20.0f },
    {  6.0f, 26.0f, 17.0f, 35.0f },
    { 23.0f, 26.0f, 31.0f, 35.0f },
    { 37.0f, 26.0f, 45.0f, 35.0f },
};

#define NAV_BLOCK_COUNT   (int)(sizeof(s_block) / sizeof(s_block[0]))

/* 可通行网格：1 = 车心可以停 */
static bool s_free[NAV_GRID_NX][NAV_GRID_NY];

static float s_inflate = 0.0f;

/* ------------------------------------------------------------------------ */

float nav_map_inflate_dm(void)
{
    return s_inflate;
}

const float *nav_map_blocks(int *out_count)
{
    if (out_count != NULL) {
        *out_count = NAV_BLOCK_COUNT;
    }
    return &s_block[0][0];
}

/** 点是否落在某个（已按 inflate 膨胀的）街区内部或边界上 */
static bool in_block(float x, float y, float infl)
{
    for (int i = 0; i < NAV_BLOCK_COUNT; i++) {
        const float x0 = s_block[i][0] - infl;
        const float y0 = s_block[i][1] - infl;
        const float x1 = s_block[i][2] + infl;
        const float y1 = s_block[i][3] + infl;

        if (x >= x0 && x <= x1 && y >= y0 && y <= y1) {
            return true;
        }
    }
    return false;
}

bool nav_map_point_free(float x, float y)
{
    /* 出界（留出膨胀余量，车体不压场地边界线） */
    if (x < s_inflate || x > NAV_FIELD_W_DM - s_inflate) {
        return false;
    }
    if (y < s_inflate || y > NAV_FIELD_H_DM - s_inflate) {
        return false;
    }
    return !in_block(x, y, s_inflate);
}

bool nav_map_segment_free(float x0, float y0, float x1, float y1)
{
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    const float len = sqrtf(dx * dx + dy * dy);

    if (len < 1e-4f) {
        return nav_map_point_free(x0, y0);
    }

    /* 0.2dm 步长采样。路径拐角都是直角，采样够密就不会漏检 */
    const int steps = (int)(len / 0.2f) + 1;

    for (int i = 0; i <= steps; i++) {
        const float t = (float)i / (float)steps;
        if (!nav_map_point_free(x0 + dx * t, y0 + dy * t)) {
            return false;
        }
    }
    return true;
}

void nav_map_init(void)
{
    /* 用车身外接圆半径做膨胀：
     * 车 2.5 × 3.5 dm -> 半宽 1.25、半长 1.75（dm）
     * 外接圆 r = sqrt(1.25² + 1.75²) = 2.147 dm
     * 再留 0.1dm 余量，取约 2.25dm。
     *
     * ⚠ 单位换算：1 dm = 100 mm，所以「毫米 -> 分米」要除以 100，
     *   而这里要的是**半尺寸**，所以再除以 2，合起来就是 /200。
     *   （曾经写成 /20，得到 12.5dm，膨胀半径变成 21.6dm，
     *     整个场地被吃光，路径永远规划失败 —— 车表现为一动不动。） */
    const float half_w = CAR_BODY_WIDTH_MM  / 200.0f;   /* mm -> dm，且取一半 */
    const float half_l = CAR_BODY_LENGTH_MM / 200.0f;

    s_inflate = sqrtf(half_w * half_w + half_l * half_l) + 0.1f;

    /* 防御性检查：膨胀半径不可能超过场地尺寸的一半，超了就是单位写错了 */
    if (s_inflate > (NAV_FIELD_W_DM < NAV_FIELD_H_DM ? NAV_FIELD_W_DM : NAV_FIELD_H_DM) / 4.0f) {
        ESP_LOGE("nav_map", "膨胀半径 %0.2f dm 明显异常（车体尺寸单位写错了？）",
                 (double)s_inflate);
    }

    memset(s_free, 0, sizeof(s_free));

    for (int i = 0; i < NAV_GRID_NX; i++) {
        for (int j = 0; j < NAV_GRID_NY; j++) {
            s_free[i][j] = nav_map_point_free((float)i, (float)j);
        }
    }
}
