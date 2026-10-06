#include "mid_callback_byte_stream.hpp"
#include <cassert>
#include <cstring>

int main()
{
    CallbackByteStream invalid({});
    bool error = false;
    uint8_t data[4]{};
    assert(!invalid.init());
    assert(invalid.read(data, sizeof(data), 10, error) == 0 && error);

    struct State { unsigned timeout = 0; bool fail = false; } state;
    CallbackByteStream::Config config{};
    config.context = &state;
    config.read = [](void *context, uint8_t *buffer, size_t length,
                     uint32_t timeout, bool &failed) -> size_t {
        auto &s = *static_cast<State *>(context);
        s.timeout = timeout;
        failed = s.fail;
        if (failed || length == 0) { return 0; }
        buffer[0] = 42;
        return 1;
    };
    config.write = [](void *, const uint8_t *, size_t length, bool &failed) -> size_t {
        failed = false;
        return length > 1 ? 1 : length;
    };
    CallbackByteStream stream(config);
    assert(stream.init() && stream.open());
    assert(stream.read(data, sizeof(data), 37, error) == 1 && !error);
    assert(data[0] == 42 && state.timeout == 37);
    assert(stream.write(data, sizeof(data), error) == 1 && !error);
    state.fail = true;
    assert(stream.read(data, sizeof(data), 0, error) == 0 && error);
    assert(stream.close());
    assert(stream.write(data, 1, error) == 0 && error);
    assert(stream.open());
    assert(stream.write(nullptr, 1, error) == 0 && error);
}
