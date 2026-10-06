#pragma once

#include "mid_buffered_byte_stream.hpp"

/**
 * Adapt a frame-oriented link to an ordered byte stream.
 *
 * The application maps its hardware frame to a logical frameId/payload pair.
 * This adapter filters receive IDs, concatenates accepted payloads in arrival
 * order, and splits outgoing bytes into frames. It has no dependency on CAN,
 * UART, USB or any hardware frame type.
 */
class FramedByteStream final : public ByteStream
{
public:
    using FrameId = uint32_t;

    struct Config {
        void *context = nullptr;
        FrameId transmitFrameId = 0U;
        FrameId receiveFrameId = 0U;
        size_t maxFramePayload = 0U;
        bool (*writeFrame)(void *, FrameId, const uint8_t *, size_t,
                           uint32_t) = nullptr;
        uint32_t writeTimeoutMs = 100U;
        bool (*init)(void *) = nullptr;
        bool (*open)(void *) = nullptr;
        bool (*close)(void *) = nullptr;
    };

    explicit FramedByteStream(const Config &config)
        : m_config(config), m_bytes({this, writeBytes})
    {
    }

    bool init() override
    {
        if (m_initialized) { return true; }
        if (!m_config.writeFrame || m_config.maxFramePayload == 0U ||
            m_config.writeTimeoutMs == 0U ||
            (m_config.init && !m_config.init(m_config.context))) {
            return false;
        }
        m_initialized = m_bytes.init();
        return m_initialized;
    }

    bool open() override
    {
        if (m_open) { return true; }
        if (!init() || !m_bytes.open()) { return false; }
        if (m_config.open && !m_config.open(m_config.context)) {
            (void)m_bytes.close();
            return false;
        }
        m_open = true;
        return true;
    }

    bool close() override
    {
        if (!m_open) { return true; }
        if (m_config.close && !m_config.close(m_config.context)) { return false; }
        m_open = false;
        return m_bytes.close();
    }

    size_t write(const uint8_t *buffer, size_t length, bool &error) override
    {
        return m_bytes.write(buffer, length, error);
    }

    size_t read(uint8_t *buffer, size_t length, uint32_t timeoutMs,
                bool &error) override
    {
        return m_bytes.read(buffer, length, timeoutMs, error);
    }

    /** Push one hardware-independent frame from an interrupt callback.
     * @return true when the frame ID matched and the frame was consumed.
     */
    bool receiveFrameFromISR(
        FrameId frameId, const uint8_t *payload, size_t payloadLength,
        size_t *accepted = nullptr)
    {
        if (accepted) { *accepted = 0U; }
        if (frameId != m_config.receiveFrameId) { return false; }
        if (payloadLength > m_config.maxFramePayload ||
            (!payload && payloadLength != 0U)) {
            m_bytes.setErrorFromISR();
            return true;
        }
        const size_t count = m_bytes.receiveFromISR(payload, payloadLength);
        if (accepted) { *accepted = count; }
        return true;
    }

    /** Push one hardware-independent frame from task context.
     * @return true when the frame ID matched and the frame was consumed.
     */
    bool receiveFrame(
        FrameId frameId, const uint8_t *payload, size_t payloadLength,
        size_t *accepted = nullptr)
    {
        if (accepted) { *accepted = 0U; }
        if (frameId != m_config.receiveFrameId) { return false; }
        if (payloadLength > m_config.maxFramePayload ||
            (!payload && payloadLength != 0U)) {
            m_bytes.setErrorFromISR();
            return true;
        }
        const size_t count = m_bytes.receive(payload, payloadLength);
        if (accepted) { *accepted = count; }
        return true;
    }

private:
    static size_t writeBytes(
        void *context, const uint8_t *data, size_t length, bool &error)
    {
        auto &self = *static_cast<FramedByteStream *>(context);
        const TickType_t start = xTaskGetTickCount();
        size_t sent = 0U;
        error = false;
        while (sent < length) {
            const uint32_t elapsed = static_cast<uint32_t>(
                (xTaskGetTickCount() - start) * portTICK_PERIOD_MS);
            if (elapsed >= self.m_config.writeTimeoutMs) {
                error = true;
                break;
            }
            const size_t frameLength =
                (length - sent) < self.m_config.maxFramePayload
                    ? (length - sent)
                    : self.m_config.maxFramePayload;
            if (!self.m_config.writeFrame(
                    self.m_config.context,
                    self.m_config.transmitFrameId,
                    data + sent,
                    frameLength,
                    self.m_config.writeTimeoutMs - elapsed)) {
                error = true;
                break;
            }
            sent += frameLength;
        }
        return sent;
    }

    Config m_config;
    BufferedByteStream m_bytes;
    bool m_initialized = false;
    bool m_open = false;
};
