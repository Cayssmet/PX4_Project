/**
 * @file    lcd.h
 * @brief   2.4 寸 SPI TFT 彩屏（ST7789V，240x320）—— 驱动 + 自检图案
 *
 * 用的是 ESP-IDF 自带的 esp_lcd 组件（无需第三方库）：
 *   esp_lcd_panel_io_spi() + esp_lcd_panel_st7789()
 *
 * 用法：
 *   lcd_init();                  建 SPI 总线 + 点亮屏幕（约 120ms）
 *   lcd_fill(LCD_RED);           整屏填充
 *   lcd_fill_rect(x,y,w,h,c);    局部填充
 *   lcd_test_run();              自检图案（约 6 秒），之后定格，用来判读接线
 *
 * ⚠ 所有绘制都是**阻塞式** SPI 传输（整屏约 30ms），不要在 car_task / nav 任务里调，
 *   也别在插值控制环里调。后面做实时界面时再改成双缓冲 + 独立任务。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* RGB565：高 5 位红、中间 6 位绿、低 5 位蓝 */
#define LCD_RGB565(r, g, b)  ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

#define LCD_BLACK    LCD_RGB565(0, 0, 0)
#define LCD_WHITE    LCD_RGB565(255, 255, 255)
#define LCD_RED      LCD_RGB565(255, 0, 0)
#define LCD_GREEN    LCD_RGB565(0, 255, 0)
#define LCD_BLUE     LCD_RGB565(0, 0, 255)
#define LCD_YELLOW   LCD_RGB565(255, 255, 0)
#define LCD_CYAN     LCD_RGB565(0, 255, 255)
#define LCD_MAGENTA  LCD_RGB565(255, 0, 255)
#define LCD_GRAY     LCD_RGB565(128, 128, 128)

/** 初始化 SPI 总线 + 面板 + 背光。失败返回错误码，不 abort */
esp_err_t lcd_init(void);

int  lcd_width(void);
int  lcd_height(void);

/** 整屏填充 */
void lcd_fill(uint16_t color);

/** 矩形填充（自动裁剪到屏幕内；x_end/y_end 不含） */
void lcd_fill_rect(int x, int y, int w, int h, uint16_t color);

/** 画矩形边框（thickness 像素粗） */
void lcd_frame(int x, int y, int w, int h, int thickness, uint16_t color);

/** 直接把一块 RGB565 像素推给屏幕（x0,y0 为左上角，data 按行紧凑排列） */
esp_err_t lcd_blit(int x0, int y0, int w, int h, const uint16_t *data);

/** 背光亮度 0~100 */
void lcd_set_backlight(int percent);

/** 硬件探测：关背光 / 拉低 RST / 灭屏，靠肉眼判断哪根线没接对。
 *  会先阻塞约 5 秒，结束后面板已重新初始化，可以直接继续画。 */
void lcd_hw_probe(void);

/** 自检图案：探测 -> 纯色 -> 八色竖条 -> 棋盘格 -> 定格判读图。会阻塞约 12 秒 */
void lcd_test_run(void);
