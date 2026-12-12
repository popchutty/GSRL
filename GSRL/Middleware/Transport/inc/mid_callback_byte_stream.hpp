/**
 ******************************************************************************
 * @file           : mid_callback_byte_stream.hpp
 * @brief          : 将已有的同步读写回调适配为 ByteStream。
 ******************************************************************************
 */

#pragma once

#include "mid_byte_stream.hpp"

/** 将同步读写接口适配为字节流。配置按值复制，回调在中间件任务内处理硬件分帧，回调上下文须在适配器使用期间有效。 */
class CallbackByteStream final : public ByteStream
{
public:
    struct Config {
        void *context                                               = nullptr;
        size_t (*write)(void *, const uint8_t *, size_t, bool &)    = nullptr;
        size_t (*read)(void *, uint8_t *, size_t, uint32_t, bool &) = nullptr;
        bool (*init)(void *)                                        = nullptr;
        bool (*open)(void *)                                        = nullptr;
        bool (*close)(void *)                                       = nullptr;
    };

    explicit CallbackByteStream(const Config &config) : m_config(config) {}

    bool init() override
    {
        return m_config.read && m_config.write &&
               (!m_config.init || m_config.init(m_config.context));
    }

    bool open() override
    {
        if (m_open) { return true; }
        m_open = m_config.read && m_config.write &&
                 (!m_config.open || m_config.open(m_config.context));
        return m_open;
    }

    bool close() override
    {
        if (!m_open) { return true; }
        if (m_config.close && !m_config.close(m_config.context)) { return false; }
        m_open = false;
        return true;
    }

    size_t write(const uint8_t *buffer, size_t length, bool &error) override
    {
        error = !m_open || (!buffer && length != 0U);
        if (error || length == 0U) { return 0U; }
        const size_t count = m_config.write(m_config.context, buffer, length, error);
        if (count > length) {
            error = true;
            return 0U;
        }
        return count;
    }

    size_t read(uint8_t *buffer, size_t length, uint32_t timeoutMs,
                bool &error) override
    {
        error = !m_open || (!buffer && length != 0U);
        if (error || length == 0U) { return 0U; }
        const size_t count = m_config.read(
            m_config.context, buffer, length, timeoutMs, error);
        if (count > length) {
            error = true;
            return 0U;
        }
        return count;
    }

private:
    Config m_config;
    bool m_open = false;
};
