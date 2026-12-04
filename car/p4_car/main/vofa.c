/**
 * @file    vofa.c
 * @brief   VOFA+ FireWater 文本协议输出
 *
 * 一帧就是一行逗号分隔的数字，以 '\n' 结尾：
 *     1.00,2.00,3.00
 *
 * 为什么不用 printf("%f") 拼一个长字符串：newlib 的 float 格式化本身没问题
 * （本工程 CONFIG_NEWLIB_NANO_FORMAT 没开，支持 %f），但每个数单独格式化
 * 再拼起来能避免一次性占用很大的栈缓冲。
 */
#include "vofa.h"

#include <stdio.h>

#include "esp_log.h"

void vofa_mute_logs(void)
{
    /* 把所有 TAG 的日志级别压到 NONE，串口就只剩 FireWater 数据流了。
     * 代价是这之后看不到 ESP_LOG，调试完把调用去掉即可。 */
    esp_log_level_set("*", ESP_LOG_NONE);
}

void vofa_send(const float *values, int count)
{
    if (values == NULL || count <= 0) {
        return;
    }

    for (int i = 0; i < count; i++) {
        /* 第一个数前面不加逗号，其余都加 */
        printf(i == 0 ? "%.2f" : ",%.2f", values[i]);
    }
    printf("\n");
}
