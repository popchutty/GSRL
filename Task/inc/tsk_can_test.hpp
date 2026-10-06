#pragma once

#include <cstddef>
#include <cstdint>

namespace CanBoardTest {
constexpr uint32_t FRAME_ID = 0x600U;
constexpr uint8_t PAYLOAD[] = {0xA5, 0x5A, 'C', 'A', 'N', 'T', 'E', 'S'};

inline bool matches(uint32_t id, const uint8_t *data, size_t length)
{
    if (id != FRAME_ID || data == nullptr || length != sizeof(PAYLOAD)) {
        return false;
    }
    for (size_t i = 0; i < sizeof(PAYLOAD); ++i) {
        if (data[i] != PAYLOAD[i]) {
            return false;
        }
    }
    return true;
}
}
