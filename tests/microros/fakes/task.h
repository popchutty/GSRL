#pragma once
#include "FreeRTOS.h"
using TaskHandle_t = void *;
#define taskENTER_CRITICAL() do {} while (0)
#define taskEXIT_CRITICAL() do {} while (0)
inline TaskHandle_t xTaskGetCurrentTaskHandle()
{
    static thread_local int identity;
    return &identity;
}
inline void vTaskDelay(TickType_t ticks) { std::this_thread::sleep_for(std::chrono::milliseconds(ticks)); }
inline TickType_t xTaskGetTickCount()
{
    return static_cast<TickType_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}
