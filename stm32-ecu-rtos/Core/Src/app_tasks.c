/*
 * app_tasks.c — STM32 ECU FreeRTOS(CMSIS-RTOS v2) 태스크 구조
 *
 *  우선순위   태스크     주기         역할
 *  ---------  ---------  -----------  -------------------------------------------
 *  Realtime   Safety     10 ms        제어 루프 생존 감시, 멈추면 모터 직접 정지, IWDG
 *  High       Control    1 ms 고정    엔코더 → 속도 PID → PWM, 서보, 고장 판정, 지터 측정
 *  AboveNorm  Comm       이벤트       ESP32 UART 명령 파싱 → cmdQueue
 *  Low        Log        이벤트       logQueue → CSV 출력 (PC)
 *
 *  데이터 흐름
 *    UART ISR --rxByteQueue--> Comm --cmdQueue--> Control --logQueue--> Log
 *    Control --(statusMutex)--> 공유 상태 <-- Comm("S?" 질의)
 *    Log, Comm --(uartMutex)--> 로그 UART
 *
 *  실물 검증 전 초안이다. 게인·임계값은 app_config.h에 있는 임시값이다.
 */
#include "app_tasks.h"
#include "app_config.h"
#include "bsp.h"
#include "pid.h"
#include "cmsis_os2.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI_F             3.14159265f
#define CONTROL_DT_S     ((float)CONTROL_PERIOD_MS * 0.001f)
#define MPS_PER_COUNT    (PI_F * WHEEL_DIAMETER_M / ENCODER_COUNTS_PER_REV)
#define NOMINAL_PERIOD_NS ((uint32_t)CONTROL_PERIOD_MS * 1000000U)

/* ---------- RTOS 객체 ---------- */
static osMessageQueueId_t rxByteQueue;  /* ISR → Comm, uint8_t */
static osMessageQueueId_t cmdQueue;     /* Comm → Control, drive_cmd_t */
static osMessageQueueId_t logQueue;     /* Control → Log, log_sample_t */
static osMutexId_t        statusMutex;  /* g_status 보호 */
static osMutexId_t        uartMutex;    /* 로그 UART 보호 */

/* ---------- 공유 데이터 ---------- */
static ecu_status_t       g_status;              /* statusMutex로 보호 */
static volatile uint32_t  g_control_heartbeat;   /* Control이 증가, Safety가 읽음 (32비트 원자적) */
static volatile uint32_t  g_safety_faults;       /* Safety가 설정, Control이 읽음 */

static void control_task(void *arg);
static void safety_task(void *arg);
static void comm_task(void *arg);
static void log_task(void *arg);

static void fatal(void)
{
    bsp_motor_brake_all();
    for (;;) { }
}

/* ========================================================================== */
void app_init(void)
{
    bsp_init();

    const osMessageQueueAttr_t rxq_attr  = { .name = "rxByteQ" };
    const osMessageQueueAttr_t cmdq_attr = { .name = "cmdQ" };
    const osMessageQueueAttr_t logq_attr = { .name = "logQ" };
    const osMutexAttr_t st_mtx_attr   = { .name = "statusMtx", .attr_bits = osMutexPrioInherit };
    const osMutexAttr_t uart_mtx_attr = { .name = "uartMtx",   .attr_bits = osMutexPrioInherit };

    rxByteQueue = osMessageQueueNew(64, sizeof(uint8_t), &rxq_attr);
    cmdQueue    = osMessageQueueNew(8,  sizeof(drive_cmd_t), &cmdq_attr);
    logQueue    = osMessageQueueNew(16, sizeof(log_sample_t), &logq_attr);
    statusMutex = osMutexNew(&st_mtx_attr);
    uartMutex   = osMutexNew(&uart_mtx_attr);
    if (!rxByteQueue || !cmdQueue || !logQueue || !statusMutex || !uartMutex) fatal();

    memset(&g_status, 0, sizeof g_status);
    g_status.state = ECU_INIT;

    const osThreadAttr_t safety_attr  = { .name = "safety",  .priority = osPriorityRealtime,
                                          .stack_size = STACK_SAFETY };
    const osThreadAttr_t control_attr = { .name = "control", .priority = osPriorityHigh,
                                          .stack_size = STACK_CONTROL };
    const osThreadAttr_t comm_attr    = { .name = "comm",    .priority = osPriorityAboveNormal,
                                          .stack_size = STACK_COMM };
    const osThreadAttr_t log_attr     = { .name = "log",     .priority = osPriorityLow,
                                          .stack_size = STACK_LOG };

    if (!osThreadNew(safety_task,  NULL, &safety_attr))  fatal();
    if (!osThreadNew(control_task, NULL, &control_attr)) fatal();
    if (!osThreadNew(comm_task,    NULL, &comm_attr))    fatal();
    if (!osThreadNew(log_task,     NULL, &log_attr))     fatal();
}

bool app_get_status(ecu_status_t *out)
{
    if (osMutexAcquire(statusMutex, 5) != osOK) return false;
    *out = g_status;
    osMutexRelease(statusMutex);
    return true;
}

void app_log_write(const char *buf, size_t len)
{
    if (osMutexAcquire(uartMutex, 20) != osOK) return;   /* 못 잡으면 이번 줄은 버림 */
    bsp_log_uart_write(buf, len);
    osMutexRelease(uartMutex);
}

/* ISR 문맥: 타임아웃 0만 허용. 큐가 가득 차면 바이트를 버린다. */
void app_on_rx_byte(uint8_t byte)
{
    (void)osMessageQueuePut(rxByteQueue, &byte, 0, 0);
}

/* ========================================================================== */
/* 제어 태스크: 1 ms 고정 주기                                                  */
/* ========================================================================== */
static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static uint16_t steer_deg_to_us(float deg)
{
    float us = (float)SERVO_US_CENTER + deg * SERVO_US_PER_DEG;
    us = clampf(us, (float)SERVO_US_MIN, (float)SERVO_US_MAX);
    return (uint16_t)(us + 0.5f);
}

static void control_task(void *arg)
{
    (void)arg;

    pid_ctrl_t pid[WHEEL_COUNT];
    uint16_t   enc_prev[WHEEL_COUNT];
    int32_t    enc_acc[WHEEL_COUNT] = {0};
    int32_t    enc_hist[WHEEL_COUNT][SPEED_WINDOW];   /* 누적 카운트 링버퍼 */
    uint32_t   hist_idx = 0;
    uint32_t   stall_ms[WHEEL_COUNT] = {0};
    float      meas_mps[WHEEL_COUNT] = {0};
    float      duty[WHEEL_COUNT] = {0};

    for (uint32_t i = 0; i < WHEEL_COUNT; i++) {
        pid_init(&pid[i], SPEED_KP, SPEED_KI, SPEED_KD, -1.0f, 1.0f);
        enc_prev[i] = bsp_encoder_get_count(i);
        for (uint32_t k = 0; k < SPEED_WINDOW; k++) enc_hist[i][k] = 0;
    }

    drive_cmd_t cmd = {0};
    bool        have_cmd = false;
    uint32_t    last_cmd_tick = 0;
    uint32_t    faults = FAULT_CMD_TIMEOUT;   /* 첫 명령(속도 0)을 받기 전까지 정지 */
    ecu_state_t state = ECU_INIT;

    /* 지터 측정 */
    uint32_t prev_cyc = 0;
    bool     first_cycle = true;
    uint32_t win_min = UINT32_MAX, win_max = 0, win_n = 0;
    uint64_t win_sum = 0;
    uint32_t jitter_worst = 0;

    uint32_t overruns = 0, overrun_streak = 0, log_drops = 0, log_div = 0;

    uint32_t next = osKernelGetTickCount() + CONTROL_PERIOD_MS;

    for (;;) {
        osDelayUntil(next);            /* vTaskDelayUntil과 같음: 누적 오차 없는 고정 주기 */
        next += CONTROL_PERIOD_MS;

        /* ---- 1. 주기 측정 (지터) ---- */
        bsp_debug_pin_toggle();
        uint32_t cyc = bsp_cycle_count();
        if (!first_cycle) {
            uint32_t ns = (uint32_t)((uint64_t)(cyc - prev_cyc) * 1000000000ULL / CPU_HZ);
            if (ns < win_min) win_min = ns;
            if (ns > win_max) win_max = ns;
            win_sum += ns;
            win_n++;
            uint32_t dev = ns > NOMINAL_PERIOD_NS ? ns - NOMINAL_PERIOD_NS : NOMINAL_PERIOD_NS - ns;
            if (dev > jitter_worst) jitter_worst = dev;
        }
        prev_cyc = cyc;
        first_cycle = false;

        uint32_t now = osKernelGetTickCount();

        /* ---- 2. 새 명령 수신 (큐를 비우고 가장 최근 것만 사용, 기다리지 않음) ---- */
        drive_cmd_t c;
        while (osMessageQueueGet(cmdQueue, &c, NULL, 0) == osOK) {
            cmd = c;
            cmd.speed_mps = clampf(cmd.speed_mps, -SPEED_MAX_MPS, SPEED_MAX_MPS);
            cmd.steer_deg = clampf(cmd.steer_deg, -STEER_MAX_DEG, STEER_MAX_DEG);
            have_cmd = true;
            last_cmd_tick = now;
        }

        /* ---- 3. 엔코더 → 속도 (10 ms 창 이동 차분으로 양자화 잡음 감소) ---- */
        for (uint32_t i = 0; i < WHEEL_COUNT; i++) {
            uint16_t raw = bsp_encoder_get_count(i);
            enc_acc[i] += (int16_t)(uint16_t)(raw - enc_prev[i]);   /* 16비트 넘침 처리 */
            enc_prev[i] = raw;

            int32_t oldest = enc_hist[i][hist_idx];   /* SPEED_WINDOW 주기 전 값 */
            enc_hist[i][hist_idx] = enc_acc[i];
            int32_t dcount = enc_acc[i] - oldest;
            meas_mps[i] = (float)dcount * MPS_PER_COUNT / ((float)SPEED_WINDOW * CONTROL_DT_S);

            /* 센서 이상: 출력이 충분한데 창 안에서 카운트 변화가 0 */
            if (fabsf(duty[i]) > ENC_STALL_DUTY && dcount == 0) {
                stall_ms[i] += CONTROL_PERIOD_MS;
                if (stall_ms[i] >= ENC_STALL_MS) faults |= FAULT_ENC(i);   /* 래치: 재부팅 필요 */
            } else {
                stall_ms[i] = 0;
            }
        }
        hist_idx = (hist_idx + 1U) % SPEED_WINDOW;

        /* ---- 4. 고장 판정 ---- */
        bool cmd_fresh = have_cmd && (now - last_cmd_tick) <= CMD_TIMEOUT_MS;
        if (!cmd_fresh) {
            faults |= FAULT_CMD_TIMEOUT;
        } else if ((faults & FAULT_CMD_TIMEOUT) && fabsf(cmd.speed_mps) < SPEED_ZERO_EPS) {
            faults &= ~FAULT_CMD_TIMEOUT;   /* 속도 0 명령을 받아야 재기동 (갑작스런 출발 방지) */
        }
        faults |= g_safety_faults;

        /* ---- 5. 출력 ---- */
        if (faults == 0U) {
            state = ECU_RUN;
            for (uint32_t i = 0; i < WHEEL_COUNT; i++) {
                /* TODO: 조향각 기반 전자식 차동(좌우 목표속도 분배), IMU yaw 제어 */
                duty[i] = pid_update(&pid[i], cmd.speed_mps, meas_mps[i], CONTROL_DT_S);
                bsp_motor_set(i, duty[i]);
            }
            bsp_servo_set_us(steer_deg_to_us(cmd.steer_deg));
        } else {
            state = ECU_SAFE_STOP;
            for (uint32_t i = 0; i < WHEEL_COUNT; i++) {
                pid_reset(&pid[i]);
                duty[i] = 0.0f;
            }
            bsp_motor_brake_all();
            bsp_servo_set_us(SERVO_US_CENTER);
        }

        g_control_heartbeat++;

        /* ---- 6. 공유 상태 갱신: 기다리지 않음(0). 못 잡으면 다음 주기에 갱신 ---- */
        if (osMutexAcquire(statusMutex, 0) == osOK) {
            g_status.state = state;
            g_status.faults = faults;
            g_status.last_seq = cmd.seq;
            g_status.overruns = overruns;
            g_status.log_drops = log_drops;
            g_status.jitter_worst_ns = jitter_worst;
            osMutexRelease(statusMutex);
        }

        /* ---- 7. 로그 (LOG_DECIMATION 주기마다, 큐가 가득 차면 버리고 개수만 셈) ---- */
        if (++log_div >= LOG_DECIMATION) {
            log_div = 0;
            log_sample_t s;
            s.t_ms = now;
            s.target_mmps = (int32_t)lroundf(cmd.speed_mps * 1000.0f);
            for (uint32_t i = 0; i < WHEEL_COUNT; i++) {
                s.meas_mmps[i] = (int32_t)lroundf(meas_mps[i] * 1000.0f);
                s.duty_permille[i] = (int16_t)lroundf(duty[i] * 1000.0f);
            }
            s.steer_cdeg = (int16_t)lroundf(cmd.steer_deg * 100.0f);
            s.state = (uint8_t)state;
            s.faults = faults;
            s.period_min_ns = win_n ? win_min : 0;
            s.period_max_ns = win_max;
            s.period_avg_ns = win_n ? (uint32_t)(win_sum / win_n) : 0;
            s.overruns = overruns;
            if (osMessageQueuePut(logQueue, &s, 0, 0) != osOK) log_drops++;
            win_min = UINT32_MAX; win_max = 0; win_sum = 0; win_n = 0;
        }

        /* ---- 8. 데드라인 검사: 일이 다음 주기 시작 시각을 넘기면 overrun ---- */
        uint32_t done = osKernelGetTickCount();
        if ((int32_t)(done - next) >= 0) {
            overruns++;
            if (++overrun_streak >= OVERRUN_FAULT_LIMIT) faults |= FAULT_CTRL_OVERRUN;
            next = done + CONTROL_PERIOD_MS;   /* 밀린 주기를 몰아서 실행하지 않고 재동기화 */
        } else {
            overrun_streak = 0;
        }
    }
}

/* ========================================================================== */
/* 안전 태스크: 제어 루프가 살아 있는지 감시                                    */
/* 가장 높은 우선순위라야 제어 태스크가 무한루프에 빠져도 실행된다.             */
/* ========================================================================== */
static void safety_task(void *arg)
{
    (void)arg;
    uint32_t last_hb = g_control_heartbeat;
    uint32_t miss = 0;
    uint32_t next = osKernelGetTickCount() + SAFETY_PERIOD_MS;

    for (;;) {
        osDelayUntil(next);
        next += SAFETY_PERIOD_MS;

        uint32_t hb = g_control_heartbeat;
        if (hb == last_hb) {
            if (++miss >= HEARTBEAT_MISS_LIMIT) {
                g_safety_faults |= FAULT_CTRL_STALL;
                bsp_motor_brake_all();      /* 제어 태스크를 믿지 않고 직접 정지 */
            }
        } else {
            miss = 0;
            bsp_watchdog_refresh();         /* 제어 루프가 살아 있을 때만 IWDG 갱신 */
        }
        last_hb = hb;
    }
}

/* ========================================================================== */
/* 통신 태스크: ESP32 → STM32 텍스트 명령                                      */
/*   "C,<speed_mps>,<steer_deg>,<seq>\n"   예) C,0.50,-10.0,42                */
/*   "S?\n"                                상태 질의                          */
/* ESP32는 CMD_TIMEOUT_MS보다 짧은 간격(예: 50 ms)으로 명령을 계속 보내야 한다. */
/* 나중에 CAN으로 바꿀 때는 이 태스크만 바꾸고 cmdQueue 형식은 유지한다.       */
/* ========================================================================== */
static bool parse_cmd(const char *line, drive_cmd_t *out)
{
    if (line[0] != 'C' || line[1] != ',') return false;
    const char *p = line + 2;
    char *end;

    float v = strtof(p, &end);
    if (end == p || *end != ',') return false;
    p = end + 1;

    float s = strtof(p, &end);
    if (end == p || *end != ',') return false;
    p = end + 1;

    unsigned long q = strtoul(p, &end, 10);
    if (end == p) return false;
    while (*end == '\r' || *end == ' ') end++;
    if (*end != '\0') return false;
    if (!isfinite(v) || !isfinite(s)) return false;

    out->speed_mps = v;
    out->steer_deg = s;
    out->seq = (uint32_t)q;
    return true;
}

static void comm_task(void *arg)
{
    (void)arg;
    char     line[48];
    uint32_t len = 0;
    bool     overflow = false;
    uint32_t parse_errors = 0;

    for (;;) {
        uint8_t b;
        if (osMessageQueueGet(rxByteQueue, &b, NULL, osWaitForever) != osOK) continue;

        if (b != '\n') {
            if (len < sizeof line - 1U) line[len++] = (char)b;
            else overflow = true;
            continue;
        }

        line[len] = '\0';
        if (!overflow && len > 0U) {
            drive_cmd_t cmd;
            if (parse_cmd(line, &cmd)) {
                /* 큐가 가득 차면 버린다. 제어 태스크는 다음 명령을 쓰거나 타임아웃으로 정지 */
                (void)osMessageQueuePut(cmdQueue, &cmd, 0, 0);
            } else if (line[0] == 'S' && line[1] == '?') {
                ecu_status_t st;
                if (app_get_status(&st)) {
                    char out[96];
                    int n = snprintf(out, sizeof out, "S,%u,0x%02lX,%lu,%lu,%lu,%lu\n",
                                     (unsigned)st.state, (unsigned long)st.faults,
                                     (unsigned long)st.last_seq, (unsigned long)st.overruns,
                                     (unsigned long)st.log_drops, (unsigned long)st.jitter_worst_ns);
                    if (n > 0) app_log_write(out, (size_t)n < sizeof out ? (size_t)n : sizeof out - 1U);
                }
            } else {
                parse_errors++;
                char out[32];
                int n = snprintf(out, sizeof out, "E,parse,%lu\n", (unsigned long)parse_errors);
                if (n > 0) app_log_write(out, (size_t)n);
            }
        }
        len = 0;
        overflow = false;
    }
}

/* ========================================================================== */
/* 로그 태스크: CSV 출력. 가장 낮은 우선순위라 느린 UART가 제어를 방해하지 않음 */
/* ========================================================================== */
static void log_task(void *arg)
{
    (void)arg;
    static const char header[] =
        "# t_ms,target_mmps,measL_mmps,measR_mmps,dutyL_pm,dutyR_pm,steer_cdeg,"
        "state,faults,per_min_ns,per_max_ns,per_avg_ns,overruns\n";
    app_log_write(header, sizeof header - 1U);

    for (;;) {
        log_sample_t s;
        if (osMessageQueueGet(logQueue, &s, NULL, osWaitForever) != osOK) continue;

        char buf[160];
        int n = snprintf(buf, sizeof buf,
                         "L,%lu,%ld,%ld,%ld,%d,%d,%d,%u,0x%02lX,%lu,%lu,%lu,%lu\n",
                         (unsigned long)s.t_ms, (long)s.target_mmps,
                         (long)s.meas_mmps[0], (long)s.meas_mmps[1],
                         (int)s.duty_permille[0], (int)s.duty_permille[1], (int)s.steer_cdeg,
                         (unsigned)s.state, (unsigned long)s.faults,
                         (unsigned long)s.period_min_ns, (unsigned long)s.period_max_ns,
                         (unsigned long)s.period_avg_ns, (unsigned long)s.overruns);
        if (n > 0) app_log_write(buf, (size_t)n < sizeof buf ? (size_t)n : sizeof buf - 1U);
    }
}
