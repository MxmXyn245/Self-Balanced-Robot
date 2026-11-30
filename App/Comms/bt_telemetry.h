#ifndef BT_TELEMETRY_H
#define BT_TELEMETRY_H

#include <stdbool.h>

/**
 * @brief Створює таск FreeRTOS для прийому команд і відправки телеметрії через JDY-31 (USART1).
 *        Викликати всередині App_RTOS_Init() після osKernelInitialize().
 */
void BT_Telemetry_RTOS_Init(void);

#endif /* BT_TELEMETRY_H */