/*
 * PC에서 PID 로직만 검사하는 테스트 (보드 불필요)
 *   gcc -std=c11 -Wall -Wextra -I../Core/Inc test_pid.c ../Core/Src/pid.c -lm -o test_pid && ./test_pid
 */
#include "pid.h"
#include <math.h>
#include <stdio.h>

static int failures = 0;
#define CHECK(cond, msg) do { if (!(cond)) { printf("FAIL: %s\n", msg); failures++; } \
                              else { printf("ok:   %s\n", msg); } } while (0)

/* 1차 모터 모델: tau * dv/dt = K * u - v */
static float plant_step(float v, float u, float dt)
{
    const float K = 2.0f, tau = 0.08f;
    return v + dt * (K * u - v) / tau;
}

int main(void)
{
    const float dt = 0.001f;

    /* 1. 비례 동작 */
    pid_ctrl_t p;
    pid_init(&p, 2.0f, 0.0f, 0.0f, -10.0f, 10.0f);
    CHECK(fabsf(pid_update(&p, 1.0f, 0.0f, dt) - 2.0f) < 1e-6f, "P only: out = kp * err");

    /* 2. 출력 제한 */
    pid_init(&p, 100.0f, 0.0f, 0.0f, -1.0f, 1.0f);
    CHECK(pid_update(&p, 1.0f, 0.0f, dt) == 1.0f, "output clamped to out_max");
    CHECK(pid_update(&p, -1.0f, 0.0f, dt) == -1.0f, "output clamped to out_min");

    /* 3. anti-windup: 포화 상태로 오래 있어도 적분이 쌓이지 않음 */
    pid_init(&p, 1.0f, 10.0f, 0.0f, -1.0f, 1.0f);
    for (int i = 0; i < 5000; i++) (void)pid_update(&p, 5.0f, 0.0f, dt);
    CHECK(p.integ < 1.0f, "integrator does not wind up while saturated");

    /* 4. 측정값 기준 미분: 목표값 계단 변화에 미분 킥 없음 */
    pid_init(&p, 0.0f, 0.0f, 1.0f, -100.0f, 100.0f);
    (void)pid_update(&p, 0.0f, 0.0f, dt);
    CHECK(fabsf(pid_update(&p, 10.0f, 0.0f, dt)) < 1e-6f, "no derivative kick on setpoint step");

    /* 5. 폐루프: 모델 속도가 목표로 수렴, 정상상태 오차 작음 */
    pid_init(&p, 0.8f, 4.0f, 0.0f, -1.0f, 1.0f);
    float v = 0.0f;
    for (int i = 0; i < 3000; i++) v = plant_step(v, pid_update(&p, 1.0f, v, dt), dt);
    printf("      closed loop v(3 s) = %.4f\n", v);
    CHECK(fabsf(v - 1.0f) < 0.01f, "closed loop converges (steady-state error < 1%)");

    /* 6. reset */
    pid_reset(&p);
    CHECK(p.integ == 0.0f && p.first, "reset clears state");

    printf(failures ? "\n%d test(s) FAILED\n" : "\nall tests passed\n", failures);
    return failures ? 1 : 0;
}
