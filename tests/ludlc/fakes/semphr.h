#pragma once

#include "FreeRTOS.h"

static inline SemaphoreHandle_t xSemaphoreCreateMutexStatic(
    StaticSemaphore_t *storage)
{
    ++fake_mutex_create_count;
    storage->taken = 0U;
    return storage;
}

static inline BaseType_t xSemaphoreTake(
    SemaphoreHandle_t semaphore, TickType_t timeout)
{
    (void)timeout;
    if (!semaphore || semaphore->taken) return pdFALSE;
    semaphore->taken = 1U;
    return pdTRUE;
}

static inline BaseType_t xSemaphoreGive(SemaphoreHandle_t semaphore)
{
    if (!semaphore || !semaphore->taken) return pdFALSE;
    semaphore->taken = 0U;
    return pdTRUE;
}

