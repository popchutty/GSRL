#include "mid_ludlc_can_transport.hpp"

#include <array>
#include <cassert>
#include <cstdint>
#include <vector>

namespace {
struct Frame {
    uint32_t id;
    std::vector<uint8_t> data;
};

struct Writer {
    std::vector<Frame> frames;
};

bool writeFrame(
    void *context, uint32_t id, const uint8_t *data, size_t size,
    uint32_t timeoutMs)
{
    assert(timeoutMs == 100U);
    auto &writer = *static_cast<Writer *>(context);
    writer.frames.push_back({id, {data, data + size}});
    return true;
}
}

int main()
{
    const uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    uint16_t crc = 0U;
    for (uint8_t byte : check) crc = ludlcCrc16Kermit(crc, byte);
    assert(crc == 0x2189U);

    Writer writer;
    LuDLCCANTransport transport({&writer, 0x620U, 0x621U, writeFrame, 100U});
    std::array<uint8_t, 20> outgoing{};
    for (size_t index = 0; index < outgoing.size(); ++index) {
        outgoing[index] = static_cast<uint8_t>(index);
    }
    assert(transport.write(outgoing.data(), outgoing.size()));
    assert(writer.frames.size() == 3U);
    assert(writer.frames[0].id == 0x620U);
    assert(writer.frames[0].data.size() == 8U);
    assert(writer.frames[1].data.size() == 8U);
    assert(writer.frames[2].data.size() == 4U);

    const uint8_t valid[] = {0x55U, 0x10U, 0xaaU};
    assert(!transport.receiveFrameFromISR(0x622U, valid, sizeof(valid)));
    assert(!transport.receiveFrameFromISR(0x621U, valid, 9U));
    assert(transport.receiveFrameFromISR(0x621U, valid, sizeof(valid)));
    uint8_t read[8]{};
    assert(transport.read(read, sizeof(read)) == sizeof(valid));
    assert(read[0] == 0x55U && read[1] == 0x10U && read[2] == 0xaaU);

    const uint8_t fill[8] = {1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U};
    for (size_t count = 0; count < LuDLCCANTransport::RX_CAPACITY / 8U;
         ++count) {
        assert(transport.receiveFrameFromISR(0x621U, fill, sizeof(fill)));
    }
    assert(transport.receiveFrameFromISR(0x621U, fill, sizeof(fill)));
    assert(transport.stats().rxOverflow == 1U);

    const uint8_t ignored[] = {0x01U, 0x02U};
    assert(transport.receiveFrameFromISR(0x621U, ignored, sizeof(ignored)));
    const uint8_t resync[] = {0x55U, 0x42U};
    assert(transport.receiveFrameFromISR(0x621U, resync, sizeof(resync)));
    assert(transport.read(read, sizeof(read)) == sizeof(resync));
    assert(read[0] == 0x55U && read[1] == 0x42U);
    return 0;
}
