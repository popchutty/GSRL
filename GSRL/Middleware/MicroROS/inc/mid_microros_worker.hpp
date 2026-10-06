#pragma once

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include <atomic>
#include <cstdint>

/** Synchronous task-to-task calls with bounded queue storage, no heap allocation.
 * Only the attached task executes work. Callers must be RTOS tasks; they must
 * not be deleted while waiting. A queued call waits until completion so borrowed
 * message buffers and callback contexts cannot expire in the queue.
 */
class MicroROSWorker
{
public:
    MicroROSWorker()
        : m_queue(xQueueCreateStatic(QUEUE_LENGTH, sizeof(Call *), m_storage, &m_queueStorage))
    {
        configASSERT(m_queue != nullptr);
    }

    bool attach()
    {
        TaskHandle_t expected = nullptr;
        return m_owner.compare_exchange_strong(expected, xTaskGetCurrentTaskHandle());
    }

    bool attached() const { return m_owner.load() != nullptr; }

    template<class Function>
    bool invoke(Function function, bool allowInline = false)
    {
        if (m_owner.load() == xTaskGetCurrentTaskHandle()) {
            return allowInline && function();
        }
        StaticSemaphore_t completionStorage{};
        Call call{};
        call.complete = xSemaphoreCreateBinaryStatic(&completionStorage);
        call.context = &function;
        call.execute = [](void *context) {
            return (*static_cast<Function *>(context))();
        };
        Call *pointer = &call;
        // Admission can fail without retaining caller memory. After admission,
        // returning on a timeout would leave a dangling pointer in the worker.
        if (xQueueSend(m_queue, &pointer, pdMS_TO_TICKS(100U)) != pdTRUE) {
            return false;
        }
        (void)xSemaphoreTake(call.complete, portMAX_DELAY);
        return call.result;
    }

    void processOne(TickType_t wait)
    {
        configASSERT(m_owner.load() == xTaskGetCurrentTaskHandle());
        Call *call = nullptr;
        if (xQueueReceive(m_queue, &call, wait) == pdTRUE) {
            call->result = call->execute(call->context);
            // Do not touch call after signalling: its caller may already return.
            xSemaphoreGive(call->complete);
        }
    }

    MicroROSWorker(const MicroROSWorker &) = delete;
    MicroROSWorker &operator=(const MicroROSWorker &) = delete;

private:
    struct Call {
        bool (*execute)(void *) = nullptr;
        void *context = nullptr;
        SemaphoreHandle_t complete = nullptr;
        bool result = false;
    };
    static constexpr size_t QUEUE_LENGTH = 8U;
    StaticQueue_t m_queueStorage{};
    alignas(void *) uint8_t m_storage[QUEUE_LENGTH * sizeof(Call *)]{};
    QueueHandle_t m_queue;
    std::atomic<TaskHandle_t> m_owner{nullptr};
};
