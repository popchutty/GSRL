#include "mid_ludlc_can.hpp"

#include <array>
#include <cassert>
#include <cstdint>
#include <cstring>

extern "C" {
unsigned int fake_task_notification_count;
unsigned int fake_timer_start_count;
unsigned int fake_timer_stop_count;
unsigned int fake_timer_delete_count;
unsigned int fake_mutex_create_count;
}

namespace {
struct Received {
    unsigned int count = 0U;
    uint8_t channel = 0U;
    std::array<uint8_t, 32> data{};
    size_t size = 0U;
    std::array<uint32_t, 16> values{};
};

struct Link {
    LuDLCCAN *peer = nullptr;
    bool dropNext = false;
    bool failNext = false;
    bool corruptNext = false;
};

bool writeToPeer(
    void *context, uint32_t id, const uint8_t *data, size_t size,
    uint32_t timeoutMs)
{
    assert(timeoutMs == 100U);
    auto &link = *static_cast<Link *>(context);
    if (link.failNext) {
        link.failNext = false;
        return false;
    }
    if (link.dropNext) {
        link.dropNext = false;
        return true;
    }
    if (link.corruptNext && size != 0U) {
        link.corruptNext = false;
        std::array<uint8_t, 8> corrupted{};
        std::memcpy(corrupted.data(), data, size);
        corrupted[size / 2U] ^= 0x01U;
        return link.peer &&
               link.peer->receiveFrameFromISR(id, corrupted.data(), size);
    }
    return link.peer && link.peer->receiveFrameFromISR(id, data, size);
}

void receive(
    uint8_t channel, const uint8_t *data, size_t size, void *context)
{
    auto &received = *static_cast<Received *>(context);
    ++received.count;
    received.channel = channel;
    received.size = size;
    assert(size <= received.data.size());
    std::memcpy(received.data.data(), data, size);
    if (size == sizeof(uint32_t) && received.count <= received.values.size()) {
        std::memcpy(&received.values[received.count - 1U], data, size);
    }
}

void pump(LuDLCCAN &a, LuDLCCAN &b, unsigned int iterations = 64U)
{
    for (unsigned int count = 0U; count < iterations; ++count) {
        (void)a.processOnce();
        (void)b.processOnce();
    }
}
}

int main()
{
    Link aToB, bToA;
    Received receivedA, receivedB;
    LuDLCCAN a({nullptr, 0x620U, 0x621U, receive, &receivedA, 100U,
                writeToPeer, &aToB});
    LuDLCCAN b({nullptr, 0x621U, 0x620U, receive, &receivedB, 100U,
                writeToPeer, &bToA});
    aToB.peer = &b;
    bToA.peer = &a;

    assert(a.init());
    assert(b.init());
    assert(a.connect());
    assert(b.connect());
    pump(a, b);
    assert(a.isConnected());
    assert(b.isConnected());

    const uint32_t counter = 42U;
    assert(a.send(1U, &counter, sizeof(counter)));
    pump(a, b);
    assert(receivedB.count == 1U);
    assert(receivedB.channel == 1U);
    assert(receivedB.size == sizeof(counter));
    uint32_t decoded = 0U;
    std::memcpy(&decoded, receivedB.data.data(), sizeof(decoded));
    assert(decoded == counter);

    const uint32_t dropped = 43U;
    const uint32_t following = 44U;
    aToB.dropNext = true;
    assert(a.send(1U, &dropped, sizeof(dropped)));
    assert(a.send(1U, &following, sizeof(following)));
    pump(a, b, 256U);
    assert(receivedB.count == 3U);
    assert(receivedB.values[1] == dropped);
    assert(receivedB.values[2] == following);

    const uint32_t failed = 45U;
    aToB.failNext = true;
    assert(a.send(1U, &failed, sizeof(failed)));
    pump(a, b, 256U);
    if (!a.isConnected() || !b.isConnected()) return 20;
    const uint32_t afterReconnect = 46U;
    assert(a.send(1U, &afterReconnect, sizeof(afterReconnect)));
    pump(a, b, 256U);
    assert(receivedB.values[receivedB.count - 1U] == afterReconnect);

    const uint32_t window[] = {50U, 51U, 52U, 53U, 54U};
    for (size_t index = 0U; index < 4U; ++index) {
        assert(a.send(1U, &window[index], sizeof(window[index])));
    }
    assert(!a.send(1U, &window[4], sizeof(window[4])));
    pump(a, b, 256U);
    assert(a.send(1U, &window[4], sizeof(window[4])));
    pump(a, b, 256U);
    for (size_t index = 0U; index < 5U; ++index) {
        assert(receivedB.values[receivedB.count - 5U + index] == window[index]);
    }

    const uint32_t corrupted = 55U;
    const uint32_t afterCorruption = 56U;
    aToB.corruptNext = true;
    assert(a.send(1U, &corrupted, sizeof(corrupted)));
    assert(a.send(1U, &afterCorruption, sizeof(afterCorruption)));
    pump(a, b, 256U);
    assert(receivedB.values[receivedB.count - 2U] == corrupted);
    assert(receivedB.values[receivedB.count - 1U] == afterCorruption);

    assert(b.connect());
    pump(a, b, 256U);
    assert(a.isConnected());
    assert(b.isConnected());
    const uint32_t afterPeerReset = 57U;
    assert(a.send(1U, &afterPeerReset, sizeof(afterPeerReset)));
    pump(a, b, 256U);
    assert(receivedB.values[receivedB.count - 1U] == afterPeerReset);

    assert(!a.send(0U, &counter, sizeof(counter)));
    assert(!a.send(1U, nullptr, sizeof(counter)));
    std::array<uint8_t, 33> oversized{};
    assert(!a.send(1U, oversized.data(), oversized.size()));
    return 0;
}
