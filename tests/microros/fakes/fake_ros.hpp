#pragma once
#include <cstddef>
#include <cstdint>
#include <atomic>

// Boundary doubles only: production middleware and task dispatcher are compiled
// unchanged. These are not a replacement for compiling with vendor ROS headers.
using rcl_ret_t = int;
constexpr int RCL_RET_OK = 0, RCL_RET_TIMEOUT = 1, RMW_RET_OK = 0, ON_NEW_DATA = 0;
#define RCL_MS_TO_NS(ms) ((ms) * 1000000LL)
struct rosidl_message_type_support_t {};
struct rosidl_service_type_support_t {};
struct rmw_context_t {};
struct rcl_context_t {};
struct rcl_allocator_t {
    void *(*allocate)(size_t, void *) = nullptr;
    void (*deallocate)(void *, void *) = nullptr;
    void *(*reallocate)(void *, size_t, void *) = nullptr;
    void *(*zero_allocate)(size_t, size_t, void *) = nullptr;
};
struct rclc_support_t { rcl_context_t context; };
struct rcl_node_t {};
struct rclc_executor_t {};
struct rcl_publisher_t {};
struct rcl_subscription_t {};
struct rcl_service_t {};
using rclc_subscription_callback_with_context_t = void (*)(const void *, void *);
using rclc_service_callback_with_context_t = void (*)(const void *, void *, void *);
struct uxrCustomTransport { void *args = nullptr; };
inline uxrCustomTransport fakeTransport;
inline bool (*fakeOpen)(uxrCustomTransport *) = nullptr;
inline bool (*fakeClose)(uxrCustomTransport *) = nullptr;
inline std::atomic<bool> fakeAgentAvailable{true};
inline std::atomic<int> fakePublishCount{0}, fakePublishedValue{0};
inline std::atomic<int> fakeSupports{0};
inline rclc_subscription_callback_with_context_t fakeSubscriptionCallback = nullptr;
inline void *fakeSubscriptionMessage = nullptr, *fakeSubscriptionContext = nullptr;
inline std::atomic<bool> fakeDeliverSubscription{false};
inline int rmw_uros_set_custom_transport(bool, void *args,
    bool (*open)(uxrCustomTransport *), bool (*close)(uxrCustomTransport *),
    size_t (*)(uxrCustomTransport *, const uint8_t *, size_t, uint8_t *),
    size_t (*)(uxrCustomTransport *, uint8_t *, size_t, int, uint8_t *))
{
    fakeTransport.args = args;
    fakeOpen = open;
    fakeClose = close;
    return 0;
}
inline rcl_allocator_t rcutils_get_zero_initialized_allocator() { return {}; }
inline bool rcutils_set_default_allocator(rcl_allocator_t *) { return true; }
inline rcl_node_t rcl_get_zero_initialized_node() { return {}; }
inline rclc_executor_t rclc_executor_get_zero_initialized_executor() { return {}; }
inline rcl_publisher_t rcl_get_zero_initialized_publisher() { return {}; }
inline rcl_subscription_t rcl_get_zero_initialized_subscription() { return {}; }
inline rcl_service_t rcl_get_zero_initialized_service() { return {}; }
inline int rmw_uros_ping_agent(int, int) { return fakeAgentAvailable.load() ? 0 : 2; }
inline int rclc_support_init(rclc_support_t *, int, void *, rcl_allocator_t *)
{
    if (!fakeOpen(&fakeTransport)) { return 2; }
    ++fakeSupports;
    return 0;
}
inline int rclc_support_fini(rclc_support_t *)
{
    --fakeSupports;
    fakeClose(&fakeTransport);
    return 0;
}
inline int rcl_publish(rcl_publisher_t *, const void *message, void *)
{
    fakePublishedValue = *static_cast<const int *>(message);
    ++fakePublishCount;
    return 0;
}
inline rmw_context_t *rcl_context_get_rmw_context(rcl_context_t *)
{
    static rmw_context_t context;
    return &context;
}
inline int rclc_executor_add_subscription_with_context(
    rclc_executor_t *, rcl_subscription_t *, void *message,
    rclc_subscription_callback_with_context_t callback, void *context, int)
{
    fakeSubscriptionCallback = callback;
    fakeSubscriptionMessage = message;
    fakeSubscriptionContext = context;
    return 0;
}
inline int rclc_executor_spin_some(rclc_executor_t *, int64_t)
{
    if (fakeSubscriptionCallback && fakeDeliverSubscription.exchange(false)) {
        fakeSubscriptionCallback(fakeSubscriptionMessage, fakeSubscriptionContext);
    }
    return 0;
}
inline int rclc_executor_fini(rclc_executor_t *)
{
    fakeSubscriptionCallback = nullptr;
    return 0;
}
#define FAKE_OK(name) template<class... Args> inline int name(Args...) { return 0; }
FAKE_OK(rclc_node_init_default)
FAKE_OK(rclc_executor_init)
FAKE_OK(rclc_publisher_init_best_effort)
FAKE_OK(rclc_publisher_init_default)
FAKE_OK(rclc_subscription_init_best_effort)
FAKE_OK(rclc_subscription_init_default)
FAKE_OK(rclc_service_init_best_effort)
FAKE_OK(rclc_service_init_default)
FAKE_OK(rclc_executor_add_service_with_context)
FAKE_OK(rmw_uros_sync_session)
FAKE_OK(rmw_uros_set_context_entity_destroy_session_timeout)
FAKE_OK(rcl_service_fini)
FAKE_OK(rcl_subscription_fini)
FAKE_OK(rcl_publisher_fini)
FAKE_OK(rcl_node_fini)
#undef FAKE_OK
