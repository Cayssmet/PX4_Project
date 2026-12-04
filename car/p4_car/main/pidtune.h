/**
 * @file    pidtune.h
 * @brief   速度环 PID 调参模式：两个轮子持续转动，数据实时打到 VOFA+
 *
 * 用它做什么：
 *   1. 固定目标转速让轮子一直转；
 *   2. 每隔几秒把目标转速在两个值之间跳变（阶跃），方便看超调/上升时间；
 *   3. 每 20ms 往串口发一帧 FireWater 数据，VOFA+ 里能同时看到波形和数值。
 *
 * 通道顺序（共 6 个）：
 *   t_ms, 目标RPM, 左轮RPM, 右轮RPM, 左轮占空比%, 右轮占空比%
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 进入调参模式（**不会返回**）
 *
 * 前提：电机与编码器已初始化。⚠ 轮子会一直转，务必架空。
 */
void pidtune_run(void);

#ifdef __cplusplus
}
#endif
