/**
 * @file    pid.c
 * @brief   极简 PI 控制器（带积分限幅 + 条件积分抗饱和）
 */
#include "pid.h"

#include <stdbool.h>
#include <stddef.h>

void pi_reset(pi_ctrl_t *c)
{
    if (c == NULL) {
        return;
    }
    c->integral = 0.0f;
}

float pi_update(pi_ctrl_t *c, float target, float actual, float dt_s)
{
    if (c == NULL || !c->enabled || dt_s <= 0.0f) {
        return 0.0f;
    }

    const float err = target - actual;

    /* 先用当前积分试算一次输出，判断会不会饱和 */
    float out = c->kp * err + c->ki * c->integral;

    /* 条件积分（抗饱和）：
     * 输出已经顶到上限、而误差还在往同一方向推时，别再累积积分。
     * 经典做法，能显著减少「冲过头之后再慢慢退饱和」的超调。
     * 旧版本只做了积分限幅（钳位），饱和期间积分照样涨满，退饱和很慢。 */
    const bool pushing_high = (out >= c->out_max) && (err > 0.0f);
    const bool pushing_low  = (out <= c->out_min) && (err < 0.0f);

    if (!pushing_high && !pushing_low) {
        c->integral += err * dt_s;

        if (c->integral >  c->integral_max) c->integral =  c->integral_max;
        if (c->integral < -c->integral_max) c->integral = -c->integral_max;

        out = c->kp * err + c->ki * c->integral;
    }

    if (out > c->out_max) out = c->out_max;
    if (out < c->out_min) out = c->out_min;

    return out;
}
