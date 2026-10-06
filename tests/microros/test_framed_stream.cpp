#include "mid_framed_byte_stream.hpp"
#include <cassert>
#include <vector>

struct SentFrame {
    uint32_t id;
    std::vector<uint8_t> payload;
};

int main()
{
    std::vector<SentFrame> frames;
    FramedByteStream::Config config{};
    config.context = &frames;
    config.transmitFrameId = 0x700U;
    config.receiveFrameId = 0x701U;
    config.maxFramePayload = 8U;
    config.writeFrame = [](void *context, uint32_t id, const uint8_t *data,
                           size_t length, uint32_t timeoutMs) {
        assert(timeoutMs > 0U);
        auto &output = *static_cast<std::vector<SentFrame> *>(context);
        output.push_back({id, {data, data + length}});
        return true;
    };

    FramedByteStream stream(config);
    assert(stream.init() && stream.open());

    uint8_t input[19]{};
    for (size_t i = 0U; i < sizeof(input); ++i) input[i] = static_cast<uint8_t>(i);
    bool error = false;
    assert(stream.write(input, sizeof(input), error) == sizeof(input) && !error);
    assert(frames.size() == 3U);
    assert(frames[0].id == 0x700U && frames[0].payload.size() == 8U);
    assert(frames[1].payload[0] == 8U && frames[2].payload.size() == 3U);

    size_t accepted = 99U;
    assert(!stream.receiveFrameFromISR(0x702U, input, 2U, &accepted));
    assert(accepted == 0U);
    assert(stream.receiveFrameFromISR(0x701U, input, 5U, &accepted));
    assert(accepted == 5U);
    assert(stream.receiveFrameFromISR(0x701U, input + 5U, 3U, &accepted));
    assert(accepted == 3U);
    uint8_t output[8]{};
    assert(stream.read(output, sizeof(output), 0U, error) == 8U && !error);
    for (size_t i = 0U; i < sizeof(output); ++i) assert(output[i] == i);

    assert(stream.receiveFrameFromISR(0x701U, input, 9U, &accepted));
    assert(accepted == 0U);
    assert(stream.read(output, sizeof(output), 0U, error) == 0U && error);
    assert(stream.close());
}
