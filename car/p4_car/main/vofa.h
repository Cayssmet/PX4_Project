/**
 * @file    vofa.h
 * @brief   往串口按 VOFA+ 的 FireWater 协议输出波形数据
 *
 * FireWater 是纯文本协议，一行一帧：
 *     值1,值2,值3,...,值N\n
 *
 * 在 VOFA+ 里这样接收：
 *   数据解析 → 协议选 **FireWater** → 串口选对应的 COM 口、波特率 115200
 *   然后就能看到 N 条曲线，同时右侧表格里能看到每帧的数值。
 *
 * ⚠ 本模块和 ESP_LOG 抢同一个串口：
 *   开流之前先调用 vofa_mute_logs()，否则日志行会混进数据流里，
 *   VOFA+ 会把它当成坏帧丢掉（曲线会断断续续）。
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 关掉所有 ESP_LOG 输出，给 FireWater 数据流让路
 *
 * 只影响日志，不影响其他功能。建议在打印完启动信息后调用一次。
 */
void vofa_mute_logs(void);

/**
 * @brief 发一帧数据
 * @param values  各通道的值
 * @param count   通道数量
 *
 * 内部用 %.2f 打印，帧尾是 '\n'。50Hz 下 7 个通道约 3KB/s，115200 波特率够用。
 */
void vofa_send(const float *values, int count);

#ifdef __cplusplus
}
#endif
