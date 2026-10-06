#include "mid_microros.hpp"
#include "mid_microros_allocator.h"
#include <cassert>
#include <cstdlib>
#include <thread>
#include <iostream>

extern "C" void *gsrl_microros_allocate(size_t n, void *) { return std::malloc(n); }
extern "C" void gsrl_microros_deallocate(void *p, void *) { std::free(p); }
extern "C" void *gsrl_microros_reallocate(void *p, size_t n, void *) { return std::realloc(p, n); }
extern "C" void *gsrl_microros_zero_allocate(size_t n, size_t s, void *) { return std::calloc(n, s); }

struct Stream : ByteStream {
    std::atomic<bool> opened{false};
    std::atomic<bool> failInit{false};
    std::atomic<bool> failClose{false};
    bool init() override { return !failInit.load(); }
    bool open() override { opened = true; return true; }
    bool close() override { if (failClose.load()) { return false; } opened = false; return true; }
    size_t read(uint8_t *, size_t, uint32_t, bool &error) override { error = false; return 0; }
    size_t write(const uint8_t *, size_t n, bool &error) override { error = false; return n; }
};

template<class Predicate>
void await(Predicate predicate)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
    while (!predicate()) {
        assert(std::chrono::steady_clock::now() < deadline);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

int main()
{
    // Services are application-lifetime, just like the firmware's global one.
    auto &ros = *new MicroROS;
    auto &usb = *new Stream;
    auto &uart = *new Stream;
    std::thread([&] { ros.run(); }).detach();
    auto &message = *new int(0);
    static rosidl_message_type_support_t typeSupport;
    static std::atomic<int> initCount{0}, finiCount{0};
    MicroROS::MessageType type{
        &typeSupport,
        [](void *p) { *static_cast<int *>(p) = 0; ++initCount; return true; },
        [](void *) { ++finiCount; }
    };
    assert(ros.addPublisher("/counter", message, type));
    assert(!ros.publish(message));
    assert(ros.bindTransport(usb, "usb_node"));
    await([&] { return ros.isConnected(); });
    message = 42;
    assert(ros.publish(message));
    assert(fakePublishedValue == 42);
    assert(!ros.bindTransport(uart, ""));
    assert(ros.isConnected() && usb.opened);

    assert(ros.bindTransport(uart, "uart_node"));
    assert(!usb.opened);
    await([&] { return ros.isConnected(); });
    assert(initCount == 1 && finiCount == 0 && message == 42);
    assert(ros.publish(message));
    assert(fakeSupports == 1);

    int subscriptionMessage = 0;
    MicroROS::MessageType subscriptionType{
        &typeSupport, [](void *) { return true; }, [](void *) {}
    };
    struct CallbackContext {
        MicroROS &ros;
        Stream &stream;
        int &message;
        std::atomic<bool> done{false};
    } callbackContext{ros, uart, message};
    assert(ros.addSubscription("/input", subscriptionMessage, subscriptionType,
        [](const void *, void *context) {
            auto &c = *static_cast<CallbackContext *>(context);
            assert(!c.ros.bindTransport(c.stream));
            assert(!c.ros.unbindTransport());
            assert(!c.ros.deinit());
            assert(c.ros.publish(c.message));
            c.done = true;
        }, &callbackContext));
    await([&] { return ros.isConnected(); });
    fakeDeliverSubscription = true;
    await([&] { return callbackContext.done.load(); });

    fakeAgentAvailable = false;
    await([&] { return !ros.isConnected(); });
    fakeAgentAvailable = true;
    await([&] { return ros.isConnected(); });
    assert(ros.publish(message));
    assert(initCount == 1 && finiCount == 0);

    uart.failClose = true;
    assert(!ros.bindTransport(usb));
    assert(ros.getAgentState() == MicroROS::STOPPED);
    uart.failClose = false;
    assert(ros.unbindTransport());
    assert(!uart.opened && !ros.publish(message));

    usb.failInit = true;
    assert(!ros.bindTransport(usb));
    assert(ros.getAgentState() == MicroROS::STOPPED);
    usb.failInit = false;
    assert(ros.bindTransport(usb));
    await([&] { return ros.isConnected(); });
    assert(ros.publish(message));
    assert(ros.deinit());
    assert(finiCount == 1 && fakeSupports == 0);
    assert(!usb.opened && !ros.publish(message));
    std::cout << "lifecycle tests passed\n" << std::flush;
    // Avoid destructing host doubles while the permanent RTOS task is running.
    std::exit(0);
}
