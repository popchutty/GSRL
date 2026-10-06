#pragma once
#include "FreeRTOS.h"
inline QueueHandle_t xQueueCreateStatic(size_t count, size_t size,
                                       unsigned char *, StaticQueue_t *queue)
{
    queue->capacity = count;
    queue->size = size;
    return queue;
}
inline BaseType_t xQueueSend(QueueHandle_t q, const void *value, TickType_t timeout)
{
    std::unique_lock<std::mutex> lock(q->mutex);
    if (!fakeWait(q->changed, lock, timeout, [&] { return q->items.size() < q->capacity; })) {
        return pdFALSE;
    }
    auto data = static_cast<const unsigned char *>(value);
    q->items.emplace_back(data, data + q->size);
    q->changed.notify_all();
    return pdTRUE;
}
inline BaseType_t xQueueReceive(QueueHandle_t q, void *value, TickType_t timeout)
{
    std::unique_lock<std::mutex> lock(q->mutex);
    if (!fakeWait(q->changed, lock, timeout, [&] { return !q->items.empty(); })) {
        return pdFALSE;
    }
    std::memcpy(value, q->items.front().data(), q->size);
    q->items.pop_front();
    q->changed.notify_all();
    return pdTRUE;
}
