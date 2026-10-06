#pragma once

#include <cstddef>
#include <cstdint>

namespace LudlcBoardTest {
constexpr uint8_t COUNTER_CHANNEL = 1U;
constexpr uint32_t A_TO_B_ID = 0x620U;
constexpr uint32_t B_TO_A_ID = 0x621U;

inline void encodeCounter(uint32_t value, uint8_t output[4])
{
    output[0] = static_cast<uint8_t>(value);
    output[1] = static_cast<uint8_t>(value >> 8U);
    output[2] = static_cast<uint8_t>(value >> 16U);
    output[3] = static_cast<uint8_t>(value >> 24U);
}

class CounterReceiver
{
public:
    bool accept(
        uint8_t channel, const uint8_t *data, size_t size, uint32_t &value)
    {
        if (channel != COUNTER_CHANNEL || !data || size != 4U) return false;
        const uint32_t decoded =
            static_cast<uint32_t>(data[0]) |
            (static_cast<uint32_t>(data[1]) << 8U) |
            (static_cast<uint32_t>(data[2]) << 16U) |
            (static_cast<uint32_t>(data[3]) << 24U);
        if (m_hasValue && decoded == m_lastValue) return false;
        m_hasValue = true;
        m_lastValue = decoded;
        value = decoded;
        return true;
    }

private:
    bool m_hasValue = false;
    uint32_t m_lastValue = 0U;
};
}

