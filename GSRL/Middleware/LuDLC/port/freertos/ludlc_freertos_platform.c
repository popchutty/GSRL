// SPDX-License-Identifier: Apache-2.0
#include "ludlc_platform_api.h"

#include <limits.h>

#include "ludlc_private.h"

static TickType_t microseconds_to_ticks(ludlc_timestamp_t microseconds)
{
    const uint64_t ticks =
        ((uint64_t)microseconds * configTICK_RATE_HZ + 999999ULL) /
        1000000ULL;
    if (ticks == 0U) return 1U;
    if (ticks > (uint64_t)UINT32_MAX) return (TickType_t)UINT32_MAX;
    return (TickType_t)ticks;
}

static void timer_dispatch(TimerHandle_t handle)
{
    ludlc_platform_timer_t *timer =
        (ludlc_platform_timer_t *)pvTimerGetTimerID(handle);
    if (!timer || !timer->callback) return;
    timer->callback(handle);
    if (timer->periodTicks != 0U && timer->handle != NULL) {
        (void)xTimerChangePeriod(timer->handle, timer->periodTicks, 0U);
    }
}

int ludlc_platform_init_timer(
    struct ludlc_connection *connection,
    ludlc_platform_timer_t *timer,
    ludlc_timer_cb_t callback)
{
    if (!connection || !timer || !callback) return -EINVAL;
    memset(timer, 0, sizeof(*timer));
    timer->connection = connection;
    timer->callback = callback;
    timer->handle = xTimerCreateStatic(
        "ludlc", 1U, pdFALSE, timer, timer_dispatch, &timer->storage);
    return timer->handle ? 0 : -ENOMEM;
}

int ludlc_platform_start_timer(
    ludlc_platform_timer_t *timer,
    ludlc_timestamp_t delay,
    ludlc_timestamp_t period)
{
    if (!timer || !timer->handle || delay == 0U) return -EINVAL;
    timer->periodTicks = period ? microseconds_to_ticks(period) : 0U;
    return xTimerChangePeriod(
               timer->handle, microseconds_to_ticks(delay), portMAX_DELAY) ==
                   pdPASS
               ? 0
               : -EIO;
}

int ludlc_platform_stop_timer(ludlc_platform_timer_t *timer)
{
    if (!timer || !timer->handle) return 0;
    timer->periodTicks = 0U;
    return xTimerStop(timer->handle, portMAX_DELAY) == pdPASS ? 0 : -EIO;
}

void ludlc_platform_destroy_timer(ludlc_platform_timer_t *timer)
{
    if (!timer || !timer->handle) return;
    (void)ludlc_platform_stop_timer(timer);
    (void)xTimerDelete(timer->handle, portMAX_DELAY);
    timer->handle = NULL;
    timer->connection = NULL;
    timer->callback = NULL;
}

void ludlc_platform_request_tx(struct ludlc_connection *connection)
{
    if (connection && connection->pconn.worker) {
        taskENTER_CRITICAL();
        connection->pconn.txRequested = 1U;
        taskEXIT_CRITICAL();
        (void)xTaskNotifyGive(connection->pconn.worker);
    }
}

void ludlc_platform_conn_timeout(struct ludlc_connection *connection)
{
    if (!connection) return;
    taskENTER_CRITICAL();
    connection->pconn.timedOut = 1U;
    taskEXIT_CRITICAL();
    ludlc_platform_request_tx(connection);
}

int ludlc_platform_conn_init(struct ludlc_connection *connection)
{
    if (!connection) return -EINVAL;
    if (!LUDLC_LOCK_INIT(&connection->lock)) return -ENOMEM;
    connection->pconn.worker = xTaskGetCurrentTaskHandle();
    return connection->pconn.worker ? 0 : -EINVAL;
}

void ludlc_platform_conn_destroy(struct ludlc_connection *connection)
{
    if (connection) {
        connection->pconn.worker = NULL;
        connection->pconn.txRequested = 0U;
        connection->pconn.timedOut = 0U;
    }
}

bool ludlc_platform_take_tx_request(struct ludlc_connection *connection)
{
    if (!connection) return false;
    taskENTER_CRITICAL();
    const bool requested = connection->pconn.txRequested != 0U;
    connection->pconn.txRequested = 0U;
    taskEXIT_CRITICAL();
    return requested;
}

bool ludlc_platform_take_timeout(struct ludlc_connection *connection)
{
    if (!connection) return false;
    taskENTER_CRITICAL();
    const bool timedOut = connection->pconn.timedOut != 0U;
    connection->pconn.timedOut = 0U;
    taskEXIT_CRITICAL();
    return timedOut;
}

int ludlc_default_get_timestamp(ludlc_timestamp_t *timestamp)
{
    if (!timestamp) return -EINVAL;
    *timestamp = (ludlc_timestamp_t)xTaskGetTickCount() *
                 (1000000ULL / configTICK_RATE_HZ);
    return 0;
}
