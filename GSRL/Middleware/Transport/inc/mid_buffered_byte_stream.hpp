/**
 ******************************************************************************
 * @file           : mid_buffered_byte_stream.hpp
 * @brief          : 为字节流提供中断接收缓冲、任务读取及超时等待。
 ******************************************************************************
 */

#pragma once

#include "mid_byte_stream.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include <atomic>

/** 单个生产者在任务或中断中写入已解码字节，由一个中间件任务读取。缓冲区仅保存字节，无需硬件帧信息。 */
class BufferedByteStream final : public ByteStream
{
public:
    static constexpr size_t RX_CAPACITY = 2048U;
    struct Config {
        void *context                                            = nullptr;
        size_t (*write)(void *, const uint8_t *, size_t, bool &) = nullptr;
        bool (*init)(void *)                                     = nullptr;
        bool (*open)(void *)                                     = nullptr;
        bool (*close)(void *)                                    = nullptr;
    };

    explicit BufferedByteStream(const Config &config) : m_config(config) {}

    bool init() override
    {
        return m_config.write &&
               (!m_config.init || m_config.init(m_config.context));
    }

    bool open() override
    {
        if (m_open.load()) { return true; }
        if (!m_config.write) { return false; }
        taskENTER_CRITICAL();
        m_head  = 0U;
        m_tail  = 0U;
        m_error = false;
        m_open  = true;
        taskEXIT_CRITICAL();
        if (m_config.open && !m_config.open(m_config.context)) {
            m_open = false;
            return false;
        }
        return true;
    }

    bool close() override
    {
        if (!m_open.load()) { return true; }
        if (m_config.close && !m_config.close(m_config.context)) { return false; }
        m_open = false;
        return true;
    }

    size_t receiveFromISR(const uint8_t *buffer, size_t length)
    {
        if (!m_open.load()) { return 0U; }
        if (!buffer && length != 0U) {
            m_error = true;
            return 0U;
        }
        size_t accepted = 0U;
        auto tail       = m_tail.load(std::memory_order_relaxed);
        while (accepted < length) {
            const auto next = (tail + 1U) % sizeof(m_buffer);
            if (next == m_head.load(std::memory_order_acquire)) {
                m_error = true;
                break;
            }
            m_buffer[tail] = buffer[accepted++];
            tail           = next;
            m_tail.store(tail, std::memory_order_release);
        }
        return accepted;
    }

    void setErrorFromISR() { m_error = true; }

    size_t receive(const uint8_t *buffer, size_t length)
    {
        taskENTER_CRITICAL();
        const size_t count = receiveFromISR(buffer, length);
        taskEXIT_CRITICAL();
        return count;
    }

    size_t read(uint8_t *buffer, size_t length, uint32_t timeoutMs,
                bool &error) override
    {
        const TickType_t start = xTaskGetTickCount();
        do {
            error = !m_open.load() || (!buffer && length != 0U) || m_error.load();
            if (error || length == 0U) { return 0U; }
            size_t count = 0U;
            auto head    = m_head.load(std::memory_order_relaxed);
            while (count < length &&
                   head != m_tail.load(std::memory_order_acquire)) {
                buffer[count++] = m_buffer[head];
                head            = (head + 1U) % sizeof(m_buffer);
                m_head.store(head, std::memory_order_release);
            }
            if (m_error.load()) {
                error = true;
                return 0U;
            }
            if (count != 0U) { return count; }
            if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(timeoutMs)) {
                return 0U;
            }
            vTaskDelay(1U);
        } while (true);
    }

    size_t write(const uint8_t *buffer, size_t length, bool &error) override
    {
        error = !m_open.load() || (!buffer && length != 0U);
        if (error || length == 0U) { return 0U; }
        const size_t count = m_config.write(m_config.context, buffer, length, error);
        if (count > length) {
            error = true;
            return 0U;
        }
        return count;
    }

private:
    Config m_config;
    uint8_t m_buffer[RX_CAPACITY + 1U]{};
    std::atomic<size_t> m_head{0U}, m_tail{0U};
    std::atomic<bool> m_open{false}, m_error{false};
};
