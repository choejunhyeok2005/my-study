#include "pid.h"

void pid_init(pid_ctrl_t *p, float kp, float ki, float kd, float out_min, float out_max)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->out_min = out_min;
    p->out_max = out_max;
    pid_reset(p);
}

void pid_reset(pid_ctrl_t *p)
{
    p->integ = 0.0f;
    p->prev_meas = 0.0f;
    p->first = true;
}

float pid_update(pid_ctrl_t *p, float setpoint, float meas, float dt)
{
    float err = setpoint - meas;

    float deriv = 0.0f;
    if (!p->first && dt > 0.0f) {
        deriv = -(meas - p->prev_meas) / dt;
    }
    p->first = false;
    p->prev_meas = meas;

    float integ_new = p->integ + p->ki * err * dt;
    float out = p->kp * err + integ_new + p->kd * deriv;

    if (out > p->out_max) {
        out = p->out_max;
        if (err < 0.0f) p->integ = integ_new;   /* 포화를 풀어주는 방향만 적분 허용 */
    } else if (out < p->out_min) {
        out = p->out_min;
        if (err > 0.0f) p->integ = integ_new;
    } else {
        p->integ = integ_new;
    }
    return out;
}
