#include "mid_microros_worker.hpp"
#include <atomic>
#include <cassert>
#include <thread>
#include <vector>

int main()
{
    MicroROSWorker worker;
    std::atomic<bool> stop{false};
    std::atomic<int> count{0};
    std::thread::id executor;
    std::thread background([&] {
        executor = std::this_thread::get_id();
        assert(worker.attach());
        assert(!worker.attach());
        while (!stop.load()) { worker.processOne(1); }
    });
    std::vector<std::thread> clients;
    for (int i = 0; i < 8; ++i) {
        clients.emplace_back([&] {
            for (int j = 0; j < 20; ++j) {
                int borrowedMessage = 42;
                assert(worker.invoke([&] {
                    assert(std::this_thread::get_id() == executor);
                    assert(borrowedMessage == 42);
                    // Lifecycle changes from a subscription callback must not
                    // destroy the executor while it is running.
                    assert(!worker.invoke([] { return true; }));
                    assert(worker.invoke([] { return true; }, true));
                    ++count;
                    borrowedMessage = 7;
                    return true;
                }));
                assert(borrowedMessage == 7);
            }
        });
    }
    for (auto &client : clients) { client.join(); }
    assert(count == 160);
    assert(!worker.invoke([] { return false; }));
    stop = true;
    background.join();
}
