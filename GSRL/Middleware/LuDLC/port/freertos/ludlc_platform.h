// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "timers.h"
#include "ludlc_types.h"

#ifndef ESHUTDOWN
#define ESHUTDOWN 108
#endif

struct ludlc_platform_connection {
    TaskHandle_t worker;
    uint32_t txRequested;
    uint32_t timedOut;
};

typedef uint32_t ludlc_platform_atomic_t;

static inline bool ludlc_platform_test_bit(
    long bit, ludlc_platform_atomic_t *value)
{
    bool set;
    taskENTER_CRITICAL();
    set = (*value & (1UL << bit)) != 0U;
    taskEXIT_CRITICAL();
    return set;
}

static inline void ludlc_platform_set_bit(
    long bit, ludlc_platform_atomic_t *value)
{
    taskENTER_CRITICAL();
    *value |= 1UL << bit;
    taskEXIT_CRITICAL();
}

static inline void ludlc_platform_clear_bit(
    long bit, ludlc_platform_atomic_t *value)
{
    taskENTER_CRITICAL();
    *value &= ~(1UL << bit);
    taskEXIT_CRITICAL();
}

static inline bool ludlc_platform_test_and_clear_bit(
    long bit, ludlc_platform_atomic_t *value)
{
    bool set;
    taskENTER_CRITICAL();
    set = (*value & (1UL << bit)) != 0U;
    *value &= ~(1UL << bit);
    taskEXIT_CRITICAL();
    return set;
}

static inline bool ludlc_platform_test_and_set_bit(
    long bit, ludlc_platform_atomic_t *value)
{
    bool set;
    taskENTER_CRITICAL();
    set = (*value & (1UL << bit)) != 0U;
    *value |= 1UL << bit;
    taskEXIT_CRITICAL();
    return set;
}

typedef struct {
    StaticSemaphore_t storage;
    SemaphoreHandle_t handle;
} ludlc_platform_lock_t;

#define LUDLC_DECLARE_LOCK(name) ludlc_platform_lock_t name
#define LUDLC_LOCK_INIT(lock) \
    ((lock)->handle = xSemaphoreCreateMutexStatic(&(lock)->storage))
#define LUDLC_LOCK(lock) \
    ((void)xSemaphoreTake((lock)->handle, portMAX_DELAY))
#define LUDLC_UNLOCK(lock) ((void)xSemaphoreGive((lock)->handle))

#define LUDLC_CSUM_INIT_VALUE ((ludlc_csum_t)0U)
#define LUDLC_CSUM_VERIFY_VALUE ((ludlc_csum_t)0U)
#define LUDLC_CSUM_HTON(checksum) (checksum)

static inline void *ludlc_platform_alloc(size_t size)
{
    void *memory = pvPortMalloc(size);
    if (memory) memset(memory, 0, size);
    return memory;
}

static inline void ludlc_platform_free(void *memory)
{
    vPortFree(memory);
}

typedef TimerHandle_t ludlc_platform_timer_arg_t;
typedef void (*ludlc_timer_cb_t)(ludlc_platform_timer_arg_t timer);

typedef struct {
    StaticTimer_t storage;
    TimerHandle_t handle;
    struct ludlc_connection *connection;
    ludlc_timer_cb_t callback;
    TickType_t periodTicks;
} ludlc_platform_timer_t;

static inline struct ludlc_connection *ludlc_timer_arg_to_conn(
    ludlc_platform_timer_arg_t handle)
{
    ludlc_platform_timer_t *timer =
        (ludlc_platform_timer_t *)pvTimerGetTimerID(handle);
    return timer ? timer->connection : NULL;
}

int ludlc_default_get_timestamp(ludlc_timestamp_t *timestamp);
bool ludlc_platform_take_tx_request(struct ludlc_connection *connection);
bool ludlc_platform_take_timeout(struct ludlc_connection *connection);
