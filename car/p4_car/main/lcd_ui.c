/**
 * @file    lcd_ui.c
 * @brief   屏幕界面：场地地图 + 规划航线 + 车位姿
 *
 * 渲染方式：先把整屏画到一块 240x320 的**色号缓冲区**（1 字节/像素），
 * 再按 16 行一批查表转成 RGB565 推给屏。
 *
 * 为什么这么做：如果每个图形都直接调 lcd_fill_rect，一条航线就要几百次
 * SPI 事务（每次都有 CASET/RASET/DC 翻转），慢到没法看。先画缓冲再整批刷，
 * 一帧只要 15 次传输。
 *
 * 代价是 75KB 静态内存（240*320），P4 内部 RAM 够用，比开 PSRAM 稳妥。
 *
 * 刷新 8Hz：整屏 150KB，40MHz 约 30ms。界面任务优先级 2，比控制任务（6）
 * 低，传输排队时会被抢占，不影响 20ms 控制周期。
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <stdarg.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"

#include "car_board.h"
#include "lcd.h"
#include "lcd_ui.h"
#include "nav.h"
#include "nav_map.h"
#include "link.h"

static const char *TAG = "lcd_ui";

#define PI_F  3.14159265f

/* ========================================================================= */
/* 5x7 点阵 ASCII（0x20 ~ 0x5A）                                             */
/* 每个字符 7 行，一个字节里 bit4 = 最左边的点                               */
/* ========================================================================= */
static const uint8_t s_font[59][7] = {
    [' ' - 32] = { 0, 0, 0, 0, 0, 0, 0 },
    ['(' - 32] = { 0b00010, 0b00100, 0b01000, 0b01000, 0b01000, 0b00100, 0b00010 },
    [')' - 32] = { 0b01000, 0b00100, 0b00010, 0b00010, 0b00010, 0b00100, 0b01000 },
    ['+' - 32] = { 0b00000, 0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00000 },
    [',' - 32] = { 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b00100, 0b01000 },
    ['-' - 32] = { 0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000 },
    ['.' - 32] = { 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b01100 },
    ['/' - 32] = { 0b00001, 0b00010, 0b00010, 0b00100, 0b01000, 0b01000, 0b10000 },
    ['0' - 32] = { 0b01110, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b01110 },
    ['1' - 32] = { 0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110 },
    ['2' - 32] = { 0b01110, 0b10001, 0b00001, 0b00010, 0b00100, 0b01000, 0b11111 },
    ['3' - 32] = { 0b11111, 0b00010, 0b00100, 0b00010, 0b00001, 0b10001, 0b01110 },
    ['4' - 32] = { 0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010 },
    ['5' - 32] = { 0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110 },
    ['6' - 32] = { 0b00110, 0b01000, 0b10000, 0b11110, 0b10001, 0b10001, 0b01110 },
    ['7' - 32] = { 0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000 },
    ['8' - 32] = { 0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110 },
    ['9' - 32] = { 0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00010, 0b01100 },
    [':' - 32] = { 0b00000, 0b01100, 0b01100, 0b00000, 0b01100, 0b01100, 0b00000 },
    ['<' - 32] = { 0b00010, 0b00100, 0b01000, 0b10000, 0b01000, 0b00100, 0b00010 },
    ['=' - 32] = { 0b00000, 0b00000, 0b11111, 0b00000, 0b11111, 0b00000, 0b00000 },
    ['>' - 32] = { 0b01000, 0b00100, 0b00010, 0b00001, 0b00010, 0b00100, 0b01000 },
    ['A' - 32] = { 0b00100, 0b01010, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001 },
    ['B' - 32] = { 0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110 },
    ['C' - 32] = { 0b01110, 0b10001, 0b10000, 0b10000, 0b10000, 0b10001, 0b01110 },
    ['D' - 32] = { 0b11110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b11110 },
    ['E' - 32] = { 0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111 },
    ['F' - 32] = { 0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000 },
    ['G' - 32] = { 0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01111 },
    ['H' - 32] = { 0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001 },
    ['I' - 32] = { 0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110 },
    ['J' - 32] = { 0b00111, 0b00010, 0b00010, 0b00010, 0b00010, 0b10010, 0b01100 },
    ['K' - 32] = { 0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001 },
    ['L' - 32] = { 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111 },
    ['M' - 32] = { 0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001 },
    ['N' - 32] = { 0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001, 0b10001 },
    ['O' - 32] = { 0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110 },
    ['P' - 32] = { 0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000 },
    ['Q' - 32] = { 0b01110, 0b10001, 0b10001, 0b10001, 0b10101, 0b10010, 0b01101 },
    ['R' - 32] = { 0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001 },
    ['S' - 32] = { 0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110 },
    ['T' - 32] = { 0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100 },
    ['U' - 32] = { 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110 },
    ['V' - 32] = { 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100 },
    ['W' - 32] = { 0b10001, 0b10001, 0b10001, 0b10101, 0b10101, 0b11011, 0b10001 },
    ['X' - 32] = { 0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001 },
    ['Y' - 32] = { 0b10001, 0b10001, 0b01010, 0b00100, 0b00100, 0b00100, 0b00100 },
    ['Z' - 32] = { 0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b11111 },
};

/* ========================================================================= */
/* 调色板（色号 -> RGB565）                                                  */
/* ========================================================================= */
enum {
    C_FIELD = 0,
    C_GRID,
    C_BLOCK,
    C_BLOCK_EDGE,
    C_ROUTE,
    C_CAR,
    C_START,
    C_TEXT,
    C_DIM,
    C_GOAL,
    C_UAV,
    C_TRACK,
    C_FIRE,
    C_COUNT
};

static const uint16_t s_pal[C_COUNT] = {
    [C_FIELD]      = LCD_RGB565( 16,  16,  18),
    [C_GRID]       = LCD_RGB565( 40,  40,  46),
    [C_BLOCK]      = LCD_RGB565( 92,  92, 100),
    [C_BLOCK_EDGE] = LCD_RGB565( 48,  48,  58),
    [C_ROUTE]      = LCD_RGB565(  0, 210,  60),
    [C_CAR]        = LCD_RGB565(255,  40,  40),
    [C_START]      = LCD_RGB565( 40, 140, 255),
    [C_TEXT]       = LCD_RGB565(235, 235, 235),
    [C_DIM]        = LCD_RGB565(140, 140, 150),
    [C_GOAL]       = LCD_RGB565(255, 170,  0),
    [C_UAV]        = LCD_RGB565( 80, 230, 255),
    [C_TRACK]      = LCD_RGB565( 30,  90, 120),
    [C_FIRE]       = LCD_RGB565(255, 110,  0),
};

/* ========================================================================= */
/* 画布                                                                      */
/* ========================================================================= */
#define FB_MAX_W   320
#define FB_MAX_H   240

static uint8_t  s_fb[FB_MAX_H][FB_MAX_W];
static uint16_t s_band[FB_MAX_W * 16];

static int s_w = 0;
static int s_h = 0;

/* 横屏 320x240 布局：
 *   顶部 32px 状态栏 | 左侧 240x200 场地 | 右侧 80px 信息栏 | 底部 8px 参数行
 * 场地 48x40dm 按 5 像素/dm 正好是 240x200。 */
#define MAP_PX_PER_DM   5
#define MAP_W           ((int)(NAV_FIELD_W_DM * MAP_PX_PER_DM))
#define MAP_H           ((int)(NAV_FIELD_H_DM * MAP_PX_PER_DM))
#define MAP_X0          0
#define MAP_Y0          32
#define MAP_Y1          (MAP_Y0 + MAP_H)
#define PANEL_X         (MAP_W + 6)

static inline int sx(float x_dm) { return MAP_X0 + (int)(x_dm * MAP_PX_PER_DM + 0.5f); }
static inline int sy(float y_dm) { return MAP_Y1 - (int)(y_dm * MAP_PX_PER_DM + 0.5f); }

/* ========================================================================= */
/* 基本绘图                                                                  */
/* ========================================================================= */
static void fb_clear(uint8_t c)
{
    for (int y = 0; y < s_h; y++) {
        memset(s_fb[y], c, (size_t)s_w);
    }
}

static void fb_rect(int x, int y, int w, int h, uint8_t c)
{
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > s_w) { w = s_w - x; }
    if (y + h > s_h) { h = s_h - y; }
    if (w <= 0 || h <= 0) {
        return;
    }
    for (int i = 0; i < h; i++) {
        memset(&s_fb[y + i][x], c, (size_t)w);
    }
}

static void fb_frame(int x, int y, int w, int h, uint8_t c)
{
    fb_rect(x, y, w, 1, c);
    fb_rect(x, y + h - 1, w, 1, c);
    fb_rect(x, y, 1, h, c);
    fb_rect(x + w - 1, y, 1, h, c);
}

static inline void fb_px(int x, int y, uint8_t c)
{
    if (x >= 0 && x < s_w && y >= 0 && y < s_h) {
        s_fb[y][x] = c;
    }
}

static void fb_line(int x0, int y0, int x1, int y1, uint8_t c)
{
    int dx = abs(x1 - x0);
    int dy = -abs(y1 - y0);
    const int step_x = (x0 < x1) ? 1 : -1;
    const int step_y = (y0 < y1) ? 1 : -1;
    int err = dx + dy;

    for (;;) {
        fb_px(x0, y0, c);
        if (x0 == x1 && y0 == y1) {
            break;
        }
        const int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += step_x; }
        if (e2 <= dx) { err += dx; y0 += step_y; }
    }
}

static void fb_disc(int cx, int cy, int r, uint8_t c)
{
    for (int dy = -r; dy <= r; dy++) {
        const int dx = (int)sqrtf((float)(r * r - dy * dy));
        for (int x = cx - dx; x <= cx + dx; x++) {
            fb_px(x, cy + dy, c);
        }
    }
}

static void fb_char(int x, int y, char ch, int scale, uint8_t c)
{
    if (ch < 32 || ch > 90) {
        ch = '.';
    }
    const uint8_t *g = s_font[(int)(ch - 32)];
    for (int r = 0; r < 7; r++) {
        const uint8_t row = g[r];
        if (row == 0) {
            continue;
        }
        for (int col = 0; col < 5; col++) {
            if (((row >> (4 - col)) & 1) != 0) {
                fb_rect(x + col * scale, y + r * scale, scale, scale, c);
            }
        }
    }
}

static void fb_text(int x, int y, const char *s, int scale, uint8_t c)
{
    while (*s != '\0') {
        fb_char(x, y, *s++, scale, c);
        x += 6 * scale;
    }
}

static void fb_textf(int x, int y, int scale, uint8_t c, const char *fmt, ...)
{
    char buf[40];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    fb_text(x, y, buf, scale, c);
}

/* ========================================================================= */
/* 各区域                                                                    */
/* ========================================================================= */
static void draw_header(const nav_pose_t *p, int n)
{
    /* 位姿 + 航向（左侧） */
    fb_textf(4, 5, 2, C_TEXT, "X%5.1f Y%5.1f H%4.0f",
             (double)p->x_dm, (double)p->y_dm, (double)p->heading_deg);

    /* 右上角：当前选中的题号，导航中变绿 */
    char m[8];
    snprintf(m, sizeof(m), "M%d", (int)link_get_selected_mission());
    fb_text(s_w - 6 - 12 * (int)strlen(m), 5, m, 2, (n > 0) ? C_ROUTE : C_GOAL);
}

static void draw_map(const nav_pose_t *p, const float *path, int n)
{
    /* 场地底色 + 外框 */
    fb_rect(MAP_X0, MAP_Y0, MAP_W, MAP_H, C_FIELD);

    /* 10dm 网格 */
    for (int x = 0; x <= (int)NAV_FIELD_W_DM; x += 10) {
        fb_line(sx((float)x), sy(0.0f), sx((float)x), sy(NAV_FIELD_H_DM), C_GRID);
    }
    for (int y = 0; y <= (int)NAV_FIELD_H_DM; y += 10) {
        fb_line(sx(0.0f), sy((float)y), sx(NAV_FIELD_W_DM), sy((float)y), C_GRID);
    }

    /* 街区：外层画膨胀区（"车心不能进"的范围），内层画街区本体 */
    int cnt = 0;
    const float *blk = nav_map_blocks(&cnt);
    const int pad = (int)(nav_map_inflate_dm() * MAP_PX_PER_DM + 0.5f);

    for (int i = 0; i < cnt; i++) {
        const float bx0 = blk[i * 4 + 0];
        const float by0 = blk[i * 4 + 1];
        const float bx1 = blk[i * 4 + 2];
        const float by1 = blk[i * 4 + 3];

        const int x0 = sx(bx0);
        const int x1 = sx(bx1);
        const int yt = sy(by1);        /* 屏幕上方 = 大 y */
        const int yb = sy(by0);

        fb_rect(x0 - pad, yt - pad, (x1 - x0) + 2 * pad, (yb - yt) + 2 * pad, C_BLOCK_EDGE);
        fb_rect(x0, yt, x1 - x0, yb - yt, C_BLOCK);

        /* 街区编号 */
        char num[2] = { (char)('1' + i), '\0' };
        fb_text((x0 + x1) / 2 - 2, (yt + yb) / 2 - 3, num, 1, C_TEXT);
    }

    /* 规划航线 */
    for (int i = 1; i < n; i++) {
        fb_line(sx(path[2 * i - 2]), sy(path[2 * i - 1]),
                sx(path[2 * i]),     sy(path[2 * i + 1]), C_ROUTE);
    }
    for (int i = 0; i < n; i++) {
        const int px = sx(path[2 * i]);
        const int py = sy(path[2 * i + 1]);
        fb_rect(px - 1, py - 1, 3, 3, C_ROUTE);
    }

    /* 目标点：橙色空心方框 */
    if (n > 0) {
        const int gx = sx(path[2 * (n - 1)]);
        const int gy = sy(path[2 * (n - 1) + 1]);
        fb_frame(gx - 3, gy - 3, 7, 7, C_GOAL);
    }

    /* 起点：蓝色实心块 */
    const int hx = sx(NAV_START_X_DM);
    const int hy = sy(NAV_START_Y_DM);
    fb_rect(hx - 2, hy - 2, 5, 5, C_START);

    /* 车：红点 + 朝向线 */
    const int cx = sx(p->x_dm);
    const int cy = sy(p->y_dm);
    const float rad = p->heading_deg * PI_F / 180.0f;
    const int ax = cx + (int)lroundf(14.0f * cosf(rad));
    const int ay = cy - (int)lroundf(14.0f * sinf(rad));
    fb_line(cx, cy, ax, ay, C_CAR);
    fb_disc(cx, cy, 3, C_CAR);

    /* ---- 无人机航迹 + 当前位置（协议 v4 的 0x01 帧）---- */
    float trk[64];
    const int tn = link_get_track(trk, 32);
    for (int i = 1; i < tn; i++) {
        fb_line(sx(trk[2 * i - 2]), sy(trk[2 * i - 1]),
                sx(trk[2 * i]),     sy(trk[2 * i + 1]), C_TRACK);
    }

    link_uav_pos_t uav;
    link_get_uav_pos(&uav);
    if (uav.valid) {
        const int ux = sx(uav.x_dm);
        const int uy = sy(uav.y_dm);
        fb_line(ux - 6, uy, ux + 6, uy, C_UAV);
        fb_line(ux, uy - 6, ux, uy + 6, C_UAV);
        fb_disc(ux, uy, 2, C_UAV);
    }

    /* ---- 火源（0x02 帧）---- */
    link_fire_t fire;
    if (link_peek_fire(&fire)) {
        const int fx = sx(fire.x_dm);
        const int fy = sy(fire.y_dm);
        fb_frame(fx - 4, fy - 4, 9, 9, C_FIRE);
        fb_frame(fx - 2, fy - 2, 5, 5, C_FIRE);
    }

    /* 场地边框 */
    fb_frame(MAP_X0, MAP_Y0, MAP_W, MAP_H, C_DIM);
}

static const char *uav_state_name(uint8_t s)
{
    static const char *const names[] = {
        "IDLE", "READY", "TAKEOFF", "PATROL", "APPROACH",
        "DESCEND", "DROP", "HOME", "LAND", "DONE", "ABORT"
    };
    return (s <= 10) ? names[s] : "?";
}

static void draw_footer(const float *path, int n)
{
    int blk = 0;
    (void)nav_map_blocks(&blk);
    const float infl = nav_map_inflate_dm();

    /* ---- 右侧信息栏（80px 宽，1 倍字约 12 个字符一行）---- */
    const int x = PANEL_X;
    int y = MAP_Y0 + 6;

    /* 当前题号 + 按键提示 */
    fb_textf(x, y, 1, C_GOAL, "MISSION %d", (int)link_get_selected_mission());
    y += 12;
#if LINK_KEY_ENABLE
    fb_text(x, y, "HOLD:SEND", 1, C_DIM);
    y += 12;
#endif

    const bool alive = link_is_alive();
    fb_text(x, y, alive ? "LINK OK" : "LINK --", 1, alive ? C_ROUTE : C_CAR);
    y += 16;

    /* 无人机坐标 + 航程 */
    link_uav_pos_t uav;
    link_get_uav_pos(&uav);
    fb_text(x, y, "UAV", 1, C_UAV);      y += 10;
    if (uav.valid) {
        fb_textf(x, y, 1, C_UAV, "%0.1f,%0.1f", (double)uav.x_dm, (double)uav.y_dm);
    } else {
        fb_text(x, y, "--", 1, C_DIM);
    }
    y += 10;
    fb_text(x, y, "ODO", 1, C_DIM);      y += 10;
    fb_textf(x, y, 1, C_TEXT, "%0.1fDM", (double)uav.odo_dm);  y += 10;

    /* 无人机状态 */
    link_uav_state_t st;
    link_get_uav_state(&st);
    fb_textf(x, y, 1, C_DIM, "ST %d", st.state);  y += 10;
    fb_text(x, y, uav_state_name(st.state), 1, C_DIM);  y += 14;

    /* 火源 */
    link_fire_t f;
    fb_text(x, y, "FIRE", 1, C_FIRE);    y += 10;
    if (link_peek_fire(&f)) {
        fb_textf(x, y, 1, C_FIRE, "%0.1f", (double)f.x_dm);  y += 10;
        fb_textf(x, y, 1, C_FIRE, "%0.1f", (double)f.y_dm);  y += 12;
    } else {
        fb_text(x, y, "--", 1, C_DIM);   y += 20;
    }

    /* 导航目标 + 路径长度 */
    fb_text(x, y, "TGT", 1, C_GOAL);     y += 10;
    if (n > 0) {
        float len = 0.0f;
        for (int i = 1; i < n; i++) {
            len += hypotf(path[2 * i] - path[2 * i - 2],
                          path[2 * i + 1] - path[2 * i - 1]);
        }
        fb_textf(x, y, 1, C_GOAL, "%0.1f", (double)path[2 * (n - 1)]);      y += 10;
        fb_textf(x, y, 1, C_GOAL, "%0.1f", (double)path[2 * (n - 1) + 1]);  y += 10;
        fb_textf(x, y, 1, C_TEXT, "%0.1fDM", (double)len);
    } else {
        fb_text(x, y, "--", 1, C_DIM);
    }

    /* ---- 底部参数行（场地正下方那 8 像素）---- */
    fb_textf(4, MAP_Y1, 1, C_DIM, "BLK %d  INFL %0.2fDM  ROT %d",
             blk, (double)infl, LCD_ROTATION);
}

/* ========================================================================= */
/* 刷屏                                                                      */
/* ========================================================================= */
static void ui_flush(void)
{
    for (int y = 0; y < s_h; y += 16) {
        int rows = s_h - y;
        if (rows > 16) {
            rows = 16;
        }
        for (int r = 0; r < rows; r++) {
            const uint8_t *src = s_fb[y + r];
            uint16_t *dst = &s_band[r * s_w];
            for (int x = 0; x < s_w; x++) {
                dst[x] = s_pal[src[x]];
            }
        }
        lcd_blit(0, y, s_w, rows, s_band);
    }
}

/* ========================================================================= */
/* 对外接口                                                                  */
/* ========================================================================= */
void lcd_ui_draw_once(void)
{
    if (s_w == 0) {
        s_w = lcd_width();
        s_h = lcd_height();
        if (s_w <= 0 || s_w > FB_MAX_W || s_h > FB_MAX_H) {
            ESP_LOGE(TAG, "屏幕 %dx%d 超出画布（%d x %d）—— 画布是按横屏开的，LCD_ROTATION 应为 1 或 3",
                     s_w, s_h, FB_MAX_W, FB_MAX_H);
            s_w = 0;
            return;
        }
    }

    nav_pose_t pose;
    nav_get_pose(&pose);

    float path[64];
    const int n = nav_get_path(path, 32);

    fb_clear(C_FIELD);
    draw_header(&pose, n);
    draw_map(&pose, path, n);
    draw_footer(path, n);
    ui_flush();
}

static void lcd_ui_task(void *arg)
{
    (void)arg;

    /* 等控制任务和陀螺仪标定稳定下来再开始刷 */
    vTaskDelay(pdMS_TO_TICKS(500));

    ESP_LOGI(TAG, "屏幕界面启动：%d x %d，%d ms 刷新一次", s_w, s_h, LCD_UI_PERIOD_MS);

    for (;;) {
        lcd_ui_draw_once();
        vTaskDelay(pdMS_TO_TICKS(LCD_UI_PERIOD_MS));
    }
}

void lcd_ui_start(void)
{
    if (s_w == 0) {
        s_w = lcd_width();
        s_h = lcd_height();
    }
    if (s_w <= 0) {
        ESP_LOGE(TAG, "屏幕未初始化，界面任务不启动");
        return;
    }
    if (xTaskCreate(lcd_ui_task, "lcd_ui", 4096, NULL, 2, NULL) != pdPASS) {
        ESP_LOGE(TAG, "界面任务创建失败");
    }
}
