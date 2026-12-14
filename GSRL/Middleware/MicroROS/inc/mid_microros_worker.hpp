/**
 ******************************************************************************
 * @file           : mid_microros_worker.hpp
 * @brief          : 通过同步请求槽和唤醒信号，将跨任务调用交给单一工作任务执行。
 ******************************************************************************
 */

#pragma once

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include <atomic>
#include <cstdint>

/** 使用单个请求槽在任务间同步调用。仅工作任务执行请求，调用任务必须等待完成，期间不能删除任务或释放消息缓冲区及回调上下文。 */
class MicroROSWorker
{
public:
    MicroROSWorker()
        : m_admission(xSemaphoreCreateMutexStatic(&m_admissionStorage)),
          m_wake(xSemaphoreCreateBinaryStatic(&m_wakeStorage))
    {
        configASSERT(m_admission != nullptr && m_wake != nullptr);
    }

    bool attach()
    {
        TaskHandle_t expected = nullptr;
        return m_owner.compare_exchange_strong(expected, xTaskGetCurrentTaskHandle());
    }

    // 周期函数在执行器之外运行，此时可在当前任务直接注册实体。
    void runCycle(void (*callback)())
    {
        m_inCycle = true;
        callback();
        m_inCycle = false;
    }
    bool attached() const { return m_owner.load() != nullptr; }
    void wake() { (void)xSemaphoreGive(m_wake); }
    /** 从中断唤醒工作任务，中断优先级须满足 FreeRTOS 对系统调用的限制。 */
    void wakeFromISR() { (void)xSemaphoreGiveFromISR(m_wake, nullptr); }

    template <class Function>
    bool invoke(Function function, bool allowInline = false)
    {
        const TaskHandle_t owner = m_owner.load();
        if (owner == nullptr) { return false; }
        if (owner == xTaskGetCurrentTaskHandle()) {
            return (allowInline || m_inCycle) && function();
        }
        StaticSemaphore_t completionStorage{};
        Call call{};
        call.complete = xSemaphoreCreateBinaryStatic(&completionStorage);
        call.context  = &function;
        call.execute  = [](void *context) {
            return (*static_cast<Function *>(context))();
        };
        // 控制请求串行执行，避免积压指向调用方数据的指针。
        if (xSemaphoreTake(m_admission, pdMS_TO_TICKS(100U)) != pdTRUE) {
            return false;
        }
        m_pending.store(&call);
        wake();
        (void)xSemaphoreTake(call.complete, portMAX_DELAY);
        (void)xSemaphoreGive(m_admission);
        return call.result;
    }

    void processOne(TickType_t wait)
    {
        configASSERT(m_owner.load() == xTaskGetCurrentTaskHandle());
        (void)xSemaphoreTake(m_wake, wait);
        Call *call = m_pending.exchange(nullptr);
        if (call != nullptr) {
            call->result = call->execute(call->context);
            // 发出完成信号后调用方可能立即返回，此后不可再访问请求。
            xSemaphoreGive(call->complete);
        }
    }

    MicroROSWorker(const MicroROSWorker &)            = delete;
    MicroROSWorker &operator=(const MicroROSWorker &) = delete;

private:
    bool m_inCycle = false;
    struct Call {
        bool (*execute)(void *)    = nullptr;
        void *context              = nullptr;
        SemaphoreHandle_t complete = nullptr;
        bool result                = false;
    };
    StaticSemaphore_t m_admissionStorage{};
    StaticSemaphore_t m_wakeStorage{};
    SemaphoreHandle_t m_admission;
    SemaphoreHandle_t m_wake;
    std::atomic<Call *> m_pending{nullptr};
    std::atomic<TaskHandle_t> m_owner{nullptr};
};
