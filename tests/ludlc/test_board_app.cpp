#include "tsk_ludlc_can_test.hpp"

#include <cassert>
#include <cstdint>

int main()
{
    LudlcBoardTest::CounterReceiver receiver;
    uint8_t encoded[4]{};
    LudlcBoardTest::encodeCounter(0x78563412U, encoded);
    uint32_t value = 0U;
    assert(receiver.accept(
        LudlcBoardTest::COUNTER_CHANNEL, encoded, sizeof(encoded), value));
    assert(value == 0x78563412U);
    assert(!receiver.accept(
        LudlcBoardTest::COUNTER_CHANNEL, encoded, sizeof(encoded), value));
    assert(!receiver.accept(
        2U, encoded, sizeof(encoded), value));
    assert(!receiver.accept(
        LudlcBoardTest::COUNTER_CHANNEL, encoded, 3U, value));
    encoded[0] = 0x13U;
    assert(receiver.accept(
        LudlcBoardTest::COUNTER_CHANNEL, encoded, sizeof(encoded), value));
    assert(value == 0x78563413U);
    return 0;
}
