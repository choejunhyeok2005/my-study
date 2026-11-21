/*
 * bsp_stm32.c — STM32G474 + HAL 구현 템플릿
 *
 * 핸들 이름(htimX, huartX)과 핀 라벨은 CubeMX 설정 예시다. 실제 .ioc와 맞춰 고칠 것.
 *   TIM1  CH1/CH2 : 후륜 좌/우 모터 PWM (예: 20 kHz)
 *   TIM2  CH1     : 조향 서보 PWM (1 MHz 카운트, 주기 20000 = 50 Hz)
 *   TIM3, TIM4    : 좌/우 엔코더 (Encoder Mode TI1 and TI2, 16비트)
 *   USART1        : ESP32 명령 수신 (RX 인터럽트, NVIC 우선순위 5 이상 숫자)
 *   LPUART1/USART2: ST-LINK 가상 COM 포트 로그
 *   GPIO 라벨      : MOT_L_IN1, MOT_L_IN2, MOT_R_IN1, MOT_R_IN2, DBG_PIN
 *
 * 모터 드라이버는 TB6612FNG처럼 IN1/IN2 + PWM 방식이라고 가정했다. 드라이버가 확정되면 수정할 것.
 */
#include "bsp.h"
#include "main.h"     /* CubeMX가 만든 핀 라벨 매크로 */

extern TIM_HandleTypeDef  htim1;
extern TIM_HandleTypeDef  htim2;
extern TIM_HandleTypeDef  htim3;
extern TIM_HandleTypeDef  htim4;
extern UART_HandleTypeDef huart1;   /* ESP32 */
extern UART_HandleTypeDef hlpuart1; /* PC 로그 */
/* extern IWDG_HandleTypeDef hiwdg; */

static uint8_t rx_byte;

void bsp_init(void)
{
    /* DWT 사이클 카운터 켜기 (지터 측정용) */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

    bsp_motor_brake_all();
    bsp_servo_set_us(1500);

    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

uint16_t bsp_encoder_get_count(uint32_t wheel)
{
    return (uint16_t)__HAL_TIM_GET_COUNTER(wheel == 0U ? &htim3 : &htim4);
}

void bsp_motor_set(uint32_t wheel, float duty)
{
    if (duty > 1.0f)  duty = 1.0f;
    if (duty < -1.0f) duty = -1.0f;

    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
    uint32_t ccr = (uint32_t)((duty >= 0.0f ? duty : -duty) * (float)arr);
    GPIO_PinState fwd = duty >= 0.0f ? GPIO_PIN_SET : GPIO_PIN_RESET;
    GPIO_PinState rev = duty >= 0.0f ? GPIO_PIN_RESET : GPIO_PIN_SET;

    if (wheel == 0U) {
        HAL_GPIO_WritePin(MOT_L_IN1_GPIO_Port, MOT_L_IN1_Pin, fwd);
        HAL_GPIO_WritePin(MOT_L_IN2_GPIO_Port, MOT_L_IN2_Pin, rev);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr);
    } else {
        HAL_GPIO_WritePin(MOT_R_IN1_GPIO_Port, MOT_R_IN1_Pin, fwd);
        HAL_GPIO_WritePin(MOT_R_IN2_GPIO_Port, MOT_R_IN2_Pin, rev);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, ccr);
    }
}

void bsp_motor_brake_all(void)
{
    /* TB6612: IN1=IN2=H → 단락 제동. 짧은 GPIO/레지스터 쓰기라 어느 태스크에서 불러도 됨 */
    HAL_GPIO_WritePin(MOT_L_IN1_GPIO_Port, MOT_L_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOT_L_IN2_GPIO_Port, MOT_L_IN2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOT_R_IN1_GPIO_Port, MOT_R_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOT_R_IN2_GPIO_Port, MOT_R_IN2_Pin, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
}

void bsp_servo_set_us(uint16_t pulse_us)
{
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse_us);   /* 1 MHz 카운트 → 1 카운트 = 1 us */
}

void bsp_log_uart_write(const char *buf, size_t len)
{
    HAL_UART_Transmit(&hlpuart1, (const uint8_t *)buf, (uint16_t)len, 50);
}

uint32_t bsp_cycle_count(void)
{
    return DWT->CYCCNT;
}

void bsp_debug_pin_toggle(void)
{
    HAL_GPIO_TogglePin(DBG_PIN_GPIO_Port, DBG_PIN_Pin);
}

void bsp_watchdog_refresh(void)
{
    /* HAL_IWDG_Refresh(&hiwdg); */
}

/* CubeMX가 다른 파일에 같은 콜백을 만들었다면 한 곳으로 합칠 것 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        app_on_rx_byte(rx_byte);
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {   /* 오버런 등 오류 후 수신 재시작 */
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}
