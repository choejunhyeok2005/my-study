# STM32 ECU — FreeRTOS 태스크 구조 (초안)

STM32G474 후륜 속도 PID·조향 서보 ECU에 쓸 FreeRTOS(CMSIS-RTOS v2) 태스크 구조 초안이다.
노션 "⏱️ FreeRTOS 실습 체크리스트"를 코드로 옮겼다.

> **상태: 실물 미검증.** PC에서 PID 단위 테스트와 `app_tasks.c` 컴파일 검사만 했다.
> STM32 빌드·플래시·통전·주행·지터 측정은 아직 하지 않았다. 게인·임계값은 모두 임시값이다.

## 태스크 구조

```
 ESP32 ──UART──▶ [ISR] ──rxByteQueue──▶ Comm ──cmdQueue──▶ Control ──logQueue──▶ Log ──▶ PC
                                         │                  │   ▲                   │
                                         │   statusMutex    ▼   │ heartbeat          │
                                         └──"S?"──▶ 공유 상태   Safety ──브레이크      │
                                                                                     │
                         uartMutex: Comm, Log가 로그 UART를 번갈아 사용 ◀────────────┘
```

| 우선순위 | 태스크 | 주기 | 역할 |
|---|---|---|---|
| Realtime | **Safety** | 10 ms | 제어 루프 heartbeat 감시. 20 ms 동안 멈추면 모터를 직접 정지하고 IWDG 갱신을 중단한다 |
| High | **Control** | 1 ms (`osDelayUntil`) | 엔코더 → 속도 추정 → 좌·우 PID → PWM, 서보, 고장 판정, 주기·지터 측정 |
| AboveNormal | **Comm** | 이벤트 | ESP32 명령 파싱 → `cmdQueue`, `S?` 상태 질의 응답 |
| Low | **Log** | 이벤트 | `logQueue` → CSV(50 Hz). 느린 UART가 제어를 방해하지 않도록 가장 낮은 우선순위 |

Safety 태스크가 Control 태스크보다 우선순위가 높은 이유: Control 태스크가 무한루프에 빠지면 그보다 낮은 태스크는 실행되지 않는다. 감시자는 감시 대상보다 높아야 한다.

## 체크리스트 대응

| 노션 체크리스트 | 구현 위치 |
|---|---|
| FreeRTOS(CMSIS-RTOS v2) 활성화 | 아래 CubeMX 설정 |
| 태스크 여러 개, 우선순위 다르게 | `app_init()` |
| 제어 태스크 1 ms 고정 주기 + 통신/로그 분리 | `control_task()`, `comm_task()`, `log_task()` |
| 큐로 데이터 전달, 뮤텍스로 공유 자원 보호 | `cmdQueue`, `logQueue`, `rxByteQueue` / `statusMutex`, `uartMutex` |
| 센서 이상 시 루프는 유지하고 안전 정지 | 엔코더 정지 판정 → `FAULT_ENC`, 명령 타임아웃 → `FAULT_CMD_TIMEOUT` |
| 제어 주기 지터 측정 | DWT `CYCCNT`(로그 `per_min/max/avg_ns`) + `DBG_PIN` 토글(오실로스코프) |

## 안전 정지 규칙

| 고장 | 조건 | 해제 |
|---|---|---|
| `CMD_TIMEOUT` (0x01) | 명령이 200 ms 동안 없음, 또는 부팅 직후 | **속도 0 명령**을 받으면 해제 (갑작스런 출발 방지) |
| `ENC_LEFT/RIGHT` (0x02/0x04) | 듀티가 30% 넘는데 150 ms 동안 엔코더 변화 없음 | 래치 (재부팅) |
| `CTRL_OVERRUN` (0x08) | 1 ms 데드라인을 연속 5회 넘김 | 래치 |
| `CTRL_STALL` (0x10) | Safety 태스크가 heartbeat 정지 감지 | 래치 |

고장이 있으면 PID 적분을 초기화하고, 모터를 제동하고, 서보를 중앙에 둔다. 제어 루프 자체는 계속 돈다.

## 통신 프로토콜 (ESP32 → STM32, 임시 텍스트)

```
C,<speed_mps>,<steer_deg>,<seq>\n     예) C,0.50,-10.0,42
S?\n                                  → S,<state>,<faults>,<seq>,<overruns>,<log_drops>,<jitter_worst_ns>
```
ESP32는 명령을 50 ms 정도 간격으로 계속 보내야 한다. 200 ms가 끊기면 안전 정지한다.
나중에 CAN으로 바꿀 때는 `comm_task()`만 교체하고 `drive_cmd_t` / `cmdQueue`는 그대로 쓴다.

## 로그 형식 (PC, CSV)

```
L,t_ms,target_mmps,measL_mmps,measR_mmps,dutyL_permille,dutyR_permille,steer_cdeg,state,faults,per_min_ns,per_max_ns,per_avg_ns,overruns
```
`printf`의 `%f` 없이도 되도록 정수(mm/s, ‰, 0.01°)로 출력한다. 50 Hz × 약 80 B이므로 로그 UART는 **460800 baud 이상**을 권장한다.

## CubeMX / STM32CubeIDE 적용 순서

1. Middleware → FREERTOS → Interface **CMSIS_V2**, `TICK_RATE_HZ = 1000`, `USE_MUTEXES` 켜기, 힙은 8 KB 이상.
2. SYS → Timebase Source를 **SysTick이 아닌 TIM6/TIM7**으로 바꾼다 (FreeRTOS가 SysTick을 사용).
3. 주변장치는 `bsp_stm32.c` 맨 위 주석대로 설정하고, GPIO 라벨(`MOT_L_IN1` 등, `DBG_PIN`)을 붙인다.
4. **USART1 인터럽트의 NVIC 우선순위는 5 이상의 숫자**로 둔다. 이 ISR이 FreeRTOS API(`osMessageQueuePut`)를 부르므로 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`보다 높으면 안 된다.
5. `Core/Inc`, `Core/Src`의 파일을 프로젝트에 복사한다. CubeMX가 만든 `defaultTask`는 지운다.
6. `main.c`에서:
   ```c
   /* USER CODE BEGIN RTOS_THREADS */
   app_init();
   /* USER CODE END RTOS_THREADS */
   ```
   (`osKernelInitialize()` 다음, `osKernelStart()` 전)
7. 처음에는 모터 전원을 끄고 LED·로그만 확인한다. 그 다음 바퀴를 띄운 상태에서 시험한다.

## 설계 메모

- **속도 추정 창 10 ms**: 1 m/s일 때 엔코더는 1 ms에 약 6.5카운트밖에 안 변한다(지름 65 mm, 1320 CPR 기준). 1 ms 차분은 양자화 잡음이 커서 10 ms 이동 차분을 쓴다. 대신 약 5 ms 지연이 생긴다.
- **`osDelayUntil`의 한계**: 주기 정확도가 틱(1 ms) 단위라 지터는 틱 인터럽트와 더 높은 우선순위 태스크(Safety) 영향을 받는다. 더 정밀하게 하려면 하드웨어 타이머 인터럽트에서 `osThreadFlagsSet`으로 제어 태스크를 깨우는 방식과 비교 측정해 볼 수 있다(포트폴리오 비교 항목 후보).
- **공유 상태 갱신**: 제어 태스크는 `osMutexAcquire(statusMutex, 0)`으로 기다리지 않는다. 뮤텍스를 못 잡으면 이번 주기 갱신을 건너뛴다. 1 ms 루프가 느린 태스크 때문에 막히면 안 되기 때문이다.
- **안전 정지는 2중**: Control 태스크가 직접 판정하고, Control 자체가 멈추면 Safety 태스크가 정지시킨다. 둘 다 죽으면 IWDG가 리셋한다(활성화 시).
- **TODO**: 조향각에 따른 좌우 목표속도 분배(전자식 차동), IMU yaw 제어, CAN 통신, 실측 기반 게인 튜닝.

## PC 테스트

```bash
cd test
gcc -std=c11 -Wall -Wextra -I../Core/Inc test_pid.c ../Core/Src/pid.c -lm -o test_pid && ./test_pid
```
P 동작, 출력 제한, anti-windup, 미분 킥 없음, 1차 모터 모델 폐루프 수렴을 확인한다(모델 상수는 가정값).

## 파일

| 파일 | 내용 |
|---|---|
| `Core/Inc/app_config.h` | 주기, 임계값, 기구 상수, 게인, 스택 크기 |
| `Core/Inc/app_types.h` | 큐 메시지, 고장 비트, 공유 상태 형식 |
| `Core/Src/app_tasks.c` | 태스크 4개, 큐·뮤텍스 생성 |
| `Core/Src/pid.c` | PID (하드웨어 독립) |
| `Core/Inc/bsp.h`, `Core/Src/bsp_stm32.c` | HAL 추상화와 STM32G474 구현 템플릿 |
| `test/test_pid.c` | PC용 PID 테스트 |
