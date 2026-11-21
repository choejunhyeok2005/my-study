/*
 * bsp.h — 하드웨어 추상화 계층
 *
 * 태스크 코드(app_tasks.c)는 HAL을 직접 부르지 않고 이 함수들만 쓴다.
 * 덕분에 보드나 모터 드라이버가 바뀌어도 bsp_stm32.c만 고치면 된다.
 */
#ifndef BSP_H
#define BSP_H

#include <stdint.h>
#include <stddef.h>

void     bsp_init(void);

/* 엔코더: 타이머 엔코더 모드의 16비트 원시 카운터 값 (넘침은 호출하는 쪽에서 처리) */
uint16_t bsp_encoder_get_count(uint32_t wheel);

/* 모터: duty -1.0 ~ +1.0 (부호 = 방향) */
void     bsp_motor_set(uint32_t wheel, float duty);
void     bsp_motor_brake_all(void);

/* 조향 RC 서보 펄스 폭 [us] */
void     bsp_servo_set_us(uint16_t pulse_us);

/* PC 로그용 UART (ST-LINK 가상 COM 포트). 블로킹 송신 */
void     bsp_log_uart_write(const char *buf, size_t len);

/* 지터 측정 */
uint32_t bsp_cycle_count(void);      /* DWT CYCCNT */
void     bsp_debug_pin_toggle(void); /* 오실로스코프/로직분석기용 GPIO */

/* 하드웨어 워치독 (IWDG). 사용하지 않으면 빈 함수 */
void     bsp_watchdog_refresh(void);

/* ESP32 UART 수신 바이트를 ISR에서 앱으로 넘기는 콜백 (app_tasks.c가 구현) */
void     app_on_rx_byte(uint8_t byte);

#endif /* BSP_H */
