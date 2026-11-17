#ifndef MOCK_TASK_H
#define MOCK_TASK_H
#include "FreeRTOS.h"
TickType_t xTaskGetTickCount(void);
void vTaskDelayUntil(TickType_t *, TickType_t);
TaskHandle_t xTaskCreateStatic(void (*)(void *), const char *, uint32_t,
                              void *, unsigned, StackType_t *, StaticTask_t *);
#endif
