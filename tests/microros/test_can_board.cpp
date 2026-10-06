#include "tsk_can_test.hpp"
#include <cassert>
#include <cstring>

int main()
{
    using namespace CanBoardTest;
    assert(matches(FRAME_ID, PAYLOAD, sizeof(PAYLOAD)));
    assert(!matches(FRAME_ID + 1U, PAYLOAD, sizeof(PAYLOAD)));
    assert(!matches(FRAME_ID, nullptr, sizeof(PAYLOAD)));
    for (size_t length = 0; length < sizeof(PAYLOAD); ++length) {
        assert(!matches(FRAME_ID, PAYLOAD, length));
    }
    assert(!matches(FRAME_ID, PAYLOAD, sizeof(PAYLOAD) + 1U));
    for (size_t i = 0; i < sizeof(PAYLOAD); ++i) {
        uint8_t altered[sizeof(PAYLOAD)];
        std::memcpy(altered, PAYLOAD, sizeof(PAYLOAD));
        altered[i] ^= 1U;
        assert(!matches(FRAME_ID, altered, sizeof(altered)));
    }
}
