#ifndef APP_TASKS_H
#define APP_TASKS_H

#include <stddef.h>
#include "app_types.h"

/* main.c에서 osKernelInitialize() 다음, osKernelStart() 전에 한 번 호출 */
void app_init(void);

/* 공유 상태 스냅샷 (뮤텍스 사용). 성공 시 true */
bool app_get_status(ecu_status_t *out);

/* 로그 UART 송신 (뮤텍스로 여러 태스크의 출력이 섞이지 않게 함) */
void app_log_write(const char *buf, size_t len);

#endif /* APP_TASKS_H */
