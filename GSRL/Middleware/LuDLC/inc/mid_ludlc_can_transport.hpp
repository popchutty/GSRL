#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

uint16_t ludlcCrc16Kermit(uint16_t checksum, uint8_t byte);

class LuDLCCANTransport
{
public:
    using FrameId = uint32_t;
    static constexpr size_t MAX_FRAME_PAYLOAD = 8U;
    static constexpr size_t RX_CAPACITY = 256U;
    static constexpr uint8_t SOF = 0x55U;

    struct Config {
        void *context = nullptr;
        FrameId transmitId = 0U;
        FrameId receiveId = 0U;
        bool (*writeFrame)(void *, FrameId, const uint8_t *, size_t,
                           uint32_t) = nullptr;
        uint32_t writeTimeoutMs = 100U;
    };

    struct Stats {
        uint32_t rxFrames;
        uint32_t rxRejected;
        uint32_t rxOverflow;
        uint32_t txFrames;
        uint32_t txErrors;
    };

    explicit LuDLCCANTransport(const Config &config) : m_config(config) {}

    bool write(const uint8_t *data, size_t size);
    bool receiveFrameFromISR(
        FrameId id, const uint8_t *data, size_t size);
    size_t read(uint8_t *data, size_t capacity);
    Stats stats() const;

private:
    bool pushFromISR(uint8_t byte);
    void resynchronizeFromISR();

    Config m_config;
    uint8_t m_rx[RX_CAPACITY + 1U]{};
    std::atomic<size_t> m_head{0U};
    std::atomic<size_t> m_tail{0U};
    std::atomic<bool> m_desynchronized{false};
    std::atomic<uint32_t> m_rxFrames{0U};
    std::atomic<uint32_t> m_rxRejected{0U};
    std::atomic<uint32_t> m_rxOverflow{0U};
    std::atomic<uint32_t> m_txFrames{0U};
    std::atomic<uint32_t> m_txErrors{0U};
};

