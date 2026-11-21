/*
 * app_config.h — ECU 튜닝 상수 모음
 *
 * 모든 값은 실물 측정 전 임시값(placeholder)이다.
 * 바퀴 지름, 엔코더 분해능, 서보 보정값, PID 게인은 실제 부품에 맞춰 바꿔야 한다.
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ---------- 주기 / 타이밍 ---------- */
#define CPU_HZ                  170000000UL /* STM32G474 최대 클럭. CubeMX 설정과 맞출 것 */
#define CONTROL_PERIOD_MS       1U          /* 제어 태스크 주기 (configTICK_RATE_HZ = 1000 가정) */
#define SAFETY_PERIOD_MS        10U         /* 안전 감시 태스크 주기 */
#define LOG_DECIMATION          20U         /* 제어 20주기마다 로그 1회 = 50 Hz */

/* ---------- 안전 ---------- */
#define CMD_TIMEOUT_MS          200U        /* 이 시간 동안 명령이 없으면 안전 정지 */
#define HEARTBEAT_MISS_LIMIT    2U          /* 안전 태스크 기준 2주기(20 ms) 동안 제어 루프가 멈추면 정지 */
#define OVERRUN_FAULT_LIMIT     5U          /* 연속 데드라인 초과 횟수 한계 */
#define ENC_STALL_MS            150U        /* 출력이 있는데 엔코더가 이 시간 동안 안 움직이면 센서 이상 */
#define ENC_STALL_DUTY          0.30f       /* 위 판정을 시작하는 최소 듀티 */
#define SPEED_ZERO_EPS          0.01f       /* 재기동 허용: 이보다 작은 목표속도 = 0으로 간주 */

/* ---------- 구동 (후륜 2개) ---------- */
#define WHEEL_COUNT             2U
#define WHEEL_DIAMETER_M        0.065f
#define ENCODER_COUNTS_PER_REV  1320.0f     /* 예: 11 PPR x 4체배 x 30:1 감속 */
#define SPEED_WINDOW            10U         /* 속도 추정 창 = 10주기(10 ms) 이동 차분 */
#define SPEED_MAX_MPS           1.5f

#define SPEED_KP                0.8f
#define SPEED_KI                4.0f
#define SPEED_KD                0.0f

/* ---------- 조향 (일반 RC 서보, ECU-ADR-006) ---------- */
#define STEER_MAX_DEG           25.0f
#define SERVO_US_CENTER         1500
#define SERVO_US_PER_DEG        20.0f       /* ±25° → ±500 us. 실측 보정 필요 */
#define SERVO_US_MIN            1000
#define SERVO_US_MAX            2000

/* ---------- 태스크 스택 (바이트) ---------- */
#define STACK_SAFETY            512U
#define STACK_CONTROL           1024U
#define STACK_COMM              1024U
#define STACK_LOG               1536U

#endif /* APP_CONFIG_H */
