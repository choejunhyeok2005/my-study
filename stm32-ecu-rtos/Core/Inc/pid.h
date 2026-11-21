/*
 * pid.h — 하드웨어와 RTOS에 의존하지 않는 PID (PC에서 단위 테스트 가능)
 *  - 미분은 측정값 기준 (목표값이 갑자기 바뀔 때 출력이 튀는 derivative kick 방지)
 *  - 출력 포화 시 적분 누적 중지 (anti-windup, 조건부 적분)
 */
#ifndef PID_H
#define PID_H

#include <stdbool.h>

typedef struct {
    float kp, ki, kd;
    float out_min, out_max;
    float integ;
    float prev_meas;
    bool  first;
} pid_ctrl_t;

void  pid_init(pid_ctrl_t *p, float kp, float ki, float kd, float out_min, float out_max);
void  pid_reset(pid_ctrl_t *p);
float pid_update(pid_ctrl_t *p, float setpoint, float meas, float dt);

#endif /* PID_H */
