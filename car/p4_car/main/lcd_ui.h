/**
 * @file    lcd_ui.h
 * @brief   屏幕界面：场地地图 + 规划航线 + 车的位置和朝向
 */
#pragma once

/** 启动界面任务（约 8Hz 刷新）。必须在 nav_init() 之后调用 */
void lcd_ui_start(void);

/** 同步画一帧（会阻塞约 20ms，调试用） */
void lcd_ui_draw_once(void);
