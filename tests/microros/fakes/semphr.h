#pragma once
#include "FreeRTOS.h"
inline SemaphoreHandle_t xSemaphoreCreateBinaryStatic(StaticSemaphore_t *s) { return s; }
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t timeout)
{
    std::unique_lock<std::mutex> lock(s->mutex);
    if (!fakeWait(s->changed, lock, timeout, [&] { return s->ready; })) { return pdFALSE; }
    s->ready = false;
    return pdTRUE;
}
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t s)
{
    std::lock_guard<std::mutex> lock(s->mutex);
    s->ready = true;
    s->changed.notify_all();
    return pdTRUE;
}
