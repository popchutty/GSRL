#include "mid_buffered_byte_stream.hpp"
#include <cassert>

int main()
{
    BufferedByteStream::Config config{};
    config.write = [](void *, const uint8_t *, size_t length, bool &error) {
        error = false;
        return length;
    };
    BufferedByteStream stream(config);
    uint8_t input[BufferedByteStream::RX_CAPACITY + 1]{};
    uint8_t output[BufferedByteStream::RX_CAPACITY]{};
    input[0] = 42;
    bool error = false;
    assert(stream.receiveFromISR(input, 1) == 0);
    assert(stream.init() && stream.open());
    assert(stream.receiveFromISR(input, 1) == 1);
    assert(stream.read(output, sizeof(output), 0, error) == 1 && !error);
    assert(output[0] == 42);
    assert(stream.read(output, 1, 0, error) == 0 && !error);
    assert(stream.receiveFromISR(input, sizeof(input)) == BufferedByteStream::RX_CAPACITY);
    assert(stream.read(output, 1, 0, error) == 0 && error);
    assert(stream.close() && stream.open());
    assert(stream.read(output, 1, 0, error) == 0 && !error);
    for (int i = 0; i < 3000; ++i) {
        input[0] = static_cast<uint8_t>(i);
        assert(stream.receiveFromISR(input, 1) == 1);
        assert(stream.read(output, 1, 0, error) == 1 && !error);
        assert(output[0] == static_cast<uint8_t>(i));
    }
    assert(stream.write(input, 1, error) == 1 && !error);
    assert(stream.close());
    assert(stream.write(input, 1, error) == 0 && error);
}
