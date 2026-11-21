/*
 * app_types.h — 태스크 사이에 주고받는 데이터 형식
 */
#ifndef APP_TYPES_H
#define APP_TYPES_H

#include <stdint.h>
#include <stdbool.h>

/* 통신 태스크 → 제어 태스크 (cmdQueue) */
typedef struct {
    float    speed_mps;   /* 목표 차속, +전진 / -후진 */
    float    steer_deg;   /* 목표 조향각, +좌 / -우 */
    uint32_t seq;         /* 명령 일련번호 (누락 확인용) */
} drive_cmd_t;

typedef enum {
    ECU_INIT = 0,
    ECU_RUN,
    ECU_SAFE_STOP
} ecu_state_t;

/* 고장 비트 */
#define FAULT_CMD_TIMEOUT    ((uint32_t)1U << 0)
#define FAULT_ENC_LEFT       ((uint32_t)1U << 1)
#define FAULT_ENC_RIGHT      ((uint32_t)1U << 2)
#define FAULT_ENC(i)         (FAULT_ENC_LEFT << (i))
#define FAULT_CTRL_OVERRUN   ((uint32_t)1U << 3)
#define FAULT_CTRL_STALL     ((uint32_t)1U << 4)   /* 안전 태스크가 설정 */

/* 제어 태스크 → 로그 태스크 (logQueue). printf 실수 지원이 없어도 되게 정수로 저장 */
typedef struct {
    uint32_t t_ms;
    int32_t  target_mmps;
    int32_t  meas_mmps[2];
    int16_t  duty_permille[2];
    int16_t  steer_cdeg;        /* 0.01도 단위 */
    uint8_t  state;
    uint32_t faults;
    uint32_t period_min_ns;     /* 이번 로그 구간의 제어 주기 최소/최대/평균 */
    uint32_t period_max_ns;
    uint32_t period_avg_ns;
    uint32_t overruns;          /* 누적 데드라인 초과 */
} log_sample_t;

/* 뮤텍스로 보호되는 공유 상태 (제어 태스크가 쓰고 다른 태스크가 읽음) */
typedef struct {
    ecu_state_t state;
    uint32_t    faults;
    uint32_t    last_seq;
    uint32_t    overruns;
    uint32_t    log_drops;
    uint32_t    jitter_worst_ns;  /* 전체 실행 동안 |주기 - 1 ms| 최댓값 */
} ecu_status_t;

#endif /* APP_TYPES_H */
