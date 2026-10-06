#pragma once

#include "FreeRTOS.h"

static inline TaskHandle_t xTaskGetCurrentTaskHandle(void)
{
    return (TaskHandle_t)(uintptr_t)1U;
}

static inline BaseType_t xTaskNotifyGive(TaskHandle_t task)
{
    if (!task) return pdFALSE;
    ++fake_task_notification_count;
    return pdTRUE;
}

static inline uint32_t ulTaskNotifyTake(
    BaseType_t clearOnExit, TickType_t timeout)
{
    (void)clearOnExit;
    (void)timeout;
    return 0U;
}

static inline void vTaskDelay(TickType_t ticks)
{
    (void)ticks;
}

static inline TickType_t xTaskGetTickCount(void)
{
    return 1234U;
}

