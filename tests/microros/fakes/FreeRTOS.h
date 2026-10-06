#pragma once
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>
using BaseType_t = int;
using TickType_t = unsigned;
constexpr int pdTRUE = 1;
constexpr int pdFALSE = 0;
constexpr TickType_t portMAX_DELAY = ~0U;
#define pdMS_TO_TICKS(ms) (ms)
#define configASSERT(value) assert(value)
constexpr unsigned portTICK_PERIOD_MS = 1;
struct StaticQueue_t {
    std::mutex mutex;
    std::condition_variable changed;
    std::deque<std::vector<unsigned char>> items;
    size_t size = 0, capacity = 0;
};
using QueueHandle_t = StaticQueue_t *;
struct StaticSemaphore_t {
    std::mutex mutex;
    std::condition_variable changed;
    bool ready = false;
};
using SemaphoreHandle_t = StaticSemaphore_t *;
template<class Predicate>
bool fakeWait(std::condition_variable &cv, std::unique_lock<std::mutex> &lock,
              TickType_t timeout, Predicate predicate)
{
    if (timeout == portMAX_DELAY) { cv.wait(lock, predicate); return true; }
    return cv.wait_for(lock, std::chrono::milliseconds(timeout), predicate);
}
