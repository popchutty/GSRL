#pragma once

#include "FreeRTOS.h"

static inline TimerHandle_t xTimerCreateStatic(
    const char *name,
    TickType_t period,
    BaseType_t reload,
    void *id,
    TimerCallbackFunction_t callback,
    StaticTimer_t *storage)
{
    (void)name;
    if (!storage || !callback || period == 0U) return NULL;
    storage->id = id;
    storage->callback = callback;
    storage->period = period;
    storage->reload = reload;
    storage->active = 0U;
    return storage;
}

static inline BaseType_t xTimerChangePeriod(
    TimerHandle_t timer, TickType_t period, TickType_t timeout)
{
    (void)timeout;
    if (!timer || period == 0U) return pdFALSE;
    timer->period = period;
    timer->active = 1U;
    ++fake_timer_start_count;
    return pdPASS;
}

static inline BaseType_t xTimerStop(TimerHandle_t timer, TickType_t timeout)
{
    (void)timeout;
    if (!timer) return pdFALSE;
    timer->active = 0U;
    ++fake_timer_stop_count;
    return pdPASS;
}

static inline BaseType_t xTimerDelete(TimerHandle_t timer, TickType_t timeout)
{
    (void)timeout;
    if (!timer) return pdFALSE;
    ++fake_timer_delete_count;
    return pdPASS;
}

static inline void *pvTimerGetTimerID(TimerHandle_t timer)
{
    return timer ? timer->id : NULL;
}

