/**
 ******************************************************************************
 * @file           : mid_microros.cpp
 * @brief          : micro-ROS 中间件实现
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "mid_microros.hpp"

#include "mid_microros_allocator.h"
#include "mid_microros_time_sync.h"

#include "FreeRTOS.h"
#include "task.h"
#include <cstring>

#include <rmw_microros/rmw_microros.h>
#include <rmw/qos_profiles.h>

/* Private constants ---------------------------------------------------------*/
namespace
{

    constexpr uint32_t AGENT_PING_PERIOD_MS      = 1000U;
    constexpr uint32_t AGENT_RETRY_PERIOD_MS     = 500U;
    constexpr uint32_t PING_TIMEOUT_MS           = 100U;
    constexpr uint8_t PING_ATTEMPTS              = 1U;
    constexpr uint32_t TIME_SYNC_PERIOD_MS       = 5000U;
    constexpr uint32_t INITIAL_TIME_SYNC_SAMPLES = 10U;
    constexpr uint32_t EXECUTOR_TIMEOUT_MS       = 0U;
    std::atomic<MicroROS *> runtimeOwner{nullptr};

}

/* Exported functions --------------------------------------------------------*/

MicroROS::MicroROS()
    : m_stream(nullptr),
      m_allocator{},
      m_support{},
      m_node{},
      m_executor{},
      m_publishers{},
      m_subscriptions{},
      m_services{},
      m_publisherCount(0U),
      m_subscriptionCount(0U),
      m_serviceCount(0U),
      m_agentState(STOPPED),
      m_lastPingTimestamp(0U),
      m_lastTimeSyncTimestamp(0U),
      m_initialized(false),
      m_supportInitialized(false),
      m_nodeInitialized(false),
      m_executorInitialized(false),
      m_timeSynchronized(false)
{
}

MicroROS::MicroROS(ByteStream &stream) : MicroROS()
{
    m_initialStream = &stream;
}

MicroROS::~MicroROS()
{
    // 运行中的服务须在应用运行期间保持有效。
    configASSERT(!m_worker.attached());
    deinitImpl();
}

bool MicroROS::changeOutput(
    ByteStream &stream,
    const char *nodeName,
    const char *nodeNamespace,
    bool transportFraming)
{
    return m_worker.invoke([&] {
        return bindTransportImpl(stream, nodeName, nodeNamespace, transportFraming);
    });
}

bool MicroROS::bindTransportImpl(
    ByteStream &stream, const char *nodeName,
    const char *nodeNamespace, bool transportFraming)
{
    // 先校验配置，避免错误参数中断现有连接。
    if (!nodeName || !nodeName[0] || !nodeNamespace ||
        std::strlen(nodeName) >= sizeof(m_nameStorage) ||
        std::strlen(nodeNamespace) >= sizeof(m_namespaceStorage)) {
        return false;
    }
    if (!unbindTransportImpl()) { return false; }
    std::strcpy(m_nameStorage, nodeName);
    std::strcpy(m_namespaceStorage, nodeNamespace);
    m_stream = &stream;
    if (!initializeTransport() ||
        !initRuntime(transportFraming)) {
        // 关闭失败时保留字节流，以便下次解绑时重试。
        if (closeTransport()) { m_stream = nullptr; }
        return false;
    }
    m_lastPingTimestamp = getTickMs() - AGENT_RETRY_PERIOD_MS;
    return true;
}

bool MicroROS::unbindTransport()
{
    return m_worker.invoke([&] { return unbindTransportImpl(); });
}

bool MicroROS::unbindTransportImpl()
{
    destroyEntities();
    m_initialized = false;
    m_agentState  = STOPPED;
    if (!closeTransport()) { return false; }
    m_stream = nullptr;
    return true;
}

void MicroROS::rebuildEntities()
{
    destroyEntities();
    if (m_initialized) {
        m_agentState        = WAITING;
        m_lastPingTimestamp = getTickMs() - AGENT_RETRY_PERIOD_MS;
    }
}

bool MicroROS::initRuntime(bool transportFraming)
{
    if (rmw_uros_set_custom_transport(
            transportFraming,
            this,
            MicroROS::transportOpen,
            MicroROS::transportClose,
            MicroROS::transportWrite,
            MicroROS::transportRead) != RMW_RET_OK) {
        return false;
    }

    m_allocator               = rcutils_get_zero_initialized_allocator();
    m_allocator.allocate      = microros_allocate;
    m_allocator.deallocate    = microros_deallocate;
    m_allocator.reallocate    = microros_reallocate;
    m_allocator.zero_allocate = microros_zero_allocate;
    if (!rcutils_set_default_allocator(&m_allocator)) {
        return false;
    }

    m_agentState    = WAITING;
    m_initialized   = true;
    return true;
}

bool MicroROS::initializeTransport()
{
    return (m_stream != nullptr) && m_stream->init();
}

bool MicroROS::openTransport()
{
    return (m_stream != nullptr) && m_stream->open();
}

bool MicroROS::closeTransport()
{
    return (m_stream == nullptr) || m_stream->close();
}

size_t MicroROS::writeTransport(
    const uint8_t *buffer,
    size_t length,
    bool &error)
{
    if (m_stream != nullptr) {
        return m_stream->write(buffer, length, error);
    }
    error = true;
    return 0U;
}

size_t MicroROS::readTransport(
    uint8_t *buffer,
    size_t length,
    uint32_t timeoutMs,
    bool &error)
{
    if (m_stream != nullptr) {
        return m_stream->read(buffer, length, timeoutMs, error);
    }
    error = true;
    return 0U;
}

bool MicroROS::transportOpen(struct uxrCustomTransport *transport)
{
    MicroROS *microROS = transport == nullptr
                             ? nullptr
                             : static_cast<MicroROS *>(transport->args);
    return (microROS != nullptr) && microROS->openTransport();
}

bool MicroROS::transportClose(struct uxrCustomTransport *transport)
{
    MicroROS *microROS = transport == nullptr
                             ? nullptr
                             : static_cast<MicroROS *>(transport->args);
    return (microROS != nullptr) && microROS->closeTransport();
}

size_t MicroROS::transportWrite(
    struct uxrCustomTransport *transport,
    const uint8_t *buffer,
    size_t length,
    uint8_t *error)
{
    MicroROS *microROS   = transport == nullptr
                               ? nullptr
                               : static_cast<MicroROS *>(transport->args);
    bool failed          = microROS == nullptr;
    const size_t written = failed
                               ? 0U
                               : microROS->writeTransport(buffer, length, failed);
    if (error != nullptr) {
        *error = failed ? 1U : 0U;
    }
    return written;
}

size_t MicroROS::transportRead(
    struct uxrCustomTransport *transport,
    uint8_t *buffer,
    size_t length,
    int timeoutMs,
    uint8_t *error)
{
    MicroROS *microROS = transport == nullptr
                             ? nullptr
                             : static_cast<MicroROS *>(transport->args);
    bool failed        = microROS == nullptr;
    const uint32_t timeout =
        timeoutMs > 0 ? static_cast<uint32_t>(timeoutMs) : 0U;
    const size_t count = failed
                             ? 0U
                             : microROS->readTransport(
                                   buffer, length, timeout, failed);
    if (error != nullptr) {
        *error = failed ? 1U : 0U;
    }
    return count;
}

bool MicroROS::addPublisherImpl(
    const char *topic,
    void *message,
    const MessageType &type,
    QoS qos)
{
    if ((topic == nullptr) ||
        (topic[0] == '\0') || (message == nullptr) ||
        (type.typeSupport == nullptr) || (type.init == nullptr) ||
        (type.fini == nullptr) ||
        (m_publisherCount >= GSRL_MICROROS_MAX_PUBLISHERS)) {
        return false;
    }
    for (size_t i = 0U; i < m_publisherCount; ++i) {
        if (m_publishers[i].message == message) {
            return false;
        }
    }
    if (!type.init(message)) {
        return false;
    }

    PublisherEntity &publisher = m_publishers[m_publisherCount++];
    publisher                  = {topic, message, type, qos, {}, false};
    rebuildEntities();
    return true;
}

bool MicroROS::addSubscriptionImpl(
    const char *topic,
    void *message,
    const MessageType &type,
    SubscriptionCallback callback,
    void *context,
    QoS qos)
{
    if ((qos == QOS_SENSOR_DATA_KEEP_LAST_1) || (topic == nullptr) ||
        (topic[0] == '\0') || (message == nullptr) || (callback == nullptr) ||
        (type.typeSupport == nullptr) || (type.init == nullptr) ||
        (type.fini == nullptr) ||
        (m_subscriptionCount >= GSRL_MICROROS_MAX_SUBSCRIPTIONS)) {
        return false;
    }
    for (size_t i = 0U; i < m_subscriptionCount; ++i) {
        if (m_subscriptions[i].message == message) {
            return false;
        }
    }
    if (!type.init(message)) {
        return false;
    }

    SubscriptionEntity &subscription = m_subscriptions[m_subscriptionCount++];
    subscription                     = {topic, message, type, callback, context, qos, {}, false};
    rebuildEntities();
    return true;
}

bool MicroROS::addServiceImpl(
    const char *service,
    void *request,
    void *response,
    const ServiceType &type,
    ServiceCallback callback,
    void *context,
    QoS qos)
{
    if ((qos == QOS_SENSOR_DATA_KEEP_LAST_1) || (service == nullptr) ||
        (service[0] == '\0') || (request == nullptr) || (response == nullptr) ||
        (callback == nullptr) || (type.typeSupport == nullptr) ||
        (type.initRequest == nullptr) || (type.finiRequest == nullptr) ||
        (type.initResponse == nullptr) || (type.finiResponse == nullptr) ||
        (m_serviceCount >= GSRL_MICROROS_MAX_SERVICES)) {
        return false;
    }
    if (!type.initRequest(request)) {
        return false;
    }
    if (!type.initResponse(response)) {
        type.finiRequest(request);
        return false;
    }

    ServiceEntity &entity = m_services[m_serviceCount++];
    entity                = {
        service, request, response, type, callback, context, qos, {}, false};
    rebuildEntities();
    return true;
}

bool MicroROS::publishImpl(const void *message)
{
    if (!isConnected() || (message == nullptr)) {
        return false;
    }
    for (size_t i = 0U; i < m_publisherCount; ++i) {
        PublisherEntity &publisher = m_publishers[i];
        if ((publisher.message == message) && publisher.entityInitialized) {
            return rcl_publish(&publisher.handle, message, nullptr) == RCL_RET_OK;
        }
    }
    return false;
}

bool MicroROS::createEntities()
{
    microros_time_sync_reset();
    m_support  = {};
    m_node     = rcl_get_zero_initialized_node();
    m_executor = rclc_executor_get_zero_initialized_executor();

    if (rclc_support_init(&m_support, 0, nullptr, &m_allocator) != RCL_RET_OK) {
        return false;
    }
    m_supportInitialized = true;
    if (rclc_node_init_default(
            &m_node, m_nameStorage, m_namespaceStorage, &m_support) != RCL_RET_OK) {
        return false;
    }
    m_nodeInitialized = true;

    const size_t executorHandleCount = m_subscriptionCount + m_serviceCount;
    if (executorHandleCount > 0U) {
        if (rclc_executor_init(
                &m_executor,
                &m_support.context,
                executorHandleCount,
                &m_allocator) != RCL_RET_OK) {
            return false;
        }
        m_executorInitialized = true;
    }

    for (size_t i = 0U; i < m_publisherCount; ++i) {
        PublisherEntity &publisher = m_publishers[i];
        publisher.handle           = rcl_get_zero_initialized_publisher();
        auto sensorQoS             = rmw_qos_profile_sensor_data;
        sensorQoS.history          = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
        sensorQoS.depth            = 1U;
        const rcl_ret_t result     = publisher.qos == QOS_SENSOR_DATA_KEEP_LAST_1
                                         ? rclc_publisher_init(
                                               &publisher.handle,
                                               &m_node,
                                               publisher.type.typeSupport,
                                               publisher.topic,
                                               &sensorQoS)
                                     : publisher.qos == QOS_BEST_EFFORT
                                         ? rclc_publisher_init_best_effort(
                                               &publisher.handle,
                                               &m_node,
                                               publisher.type.typeSupport,
                                               publisher.topic)
                                         : rclc_publisher_init_default(
                                               &publisher.handle,
                                               &m_node,
                                               publisher.type.typeSupport,
                                               publisher.topic);
        if (result != RCL_RET_OK) {
            return false;
        }
        publisher.entityInitialized = true;
    }

    for (size_t i = 0U; i < m_subscriptionCount; ++i) {
        SubscriptionEntity &subscription = m_subscriptions[i];
        subscription.handle              = rcl_get_zero_initialized_subscription();
        const rcl_ret_t result           = subscription.qos == QOS_BEST_EFFORT
                                               ? rclc_subscription_init_best_effort(
                                                     &subscription.handle,
                                                     &m_node,
                                                     subscription.type.typeSupport,
                                                     subscription.topic)
                                               : rclc_subscription_init_default(
                                                     &subscription.handle,
                                                     &m_node,
                                                     subscription.type.typeSupport,
                                                     subscription.topic);
        if (result != RCL_RET_OK) {
            return false;
        }
        subscription.entityInitialized = true;
        if (rclc_executor_add_subscription_with_context(
                &m_executor,
                &subscription.handle,
                subscription.message,
                subscription.callback,
                subscription.context,
                ON_NEW_DATA) != RCL_RET_OK) {
            return false;
        }
    }

    for (size_t i = 0U; i < m_serviceCount; ++i) {
        ServiceEntity &service = m_services[i];
        service.handle         = rcl_get_zero_initialized_service();
        const rcl_ret_t result = service.qos == QOS_BEST_EFFORT
                                     ? rclc_service_init_best_effort(
                                           &service.handle,
                                           &m_node,
                                           service.type.typeSupport,
                                           service.name)
                                     : rclc_service_init_default(
                                           &service.handle,
                                           &m_node,
                                           service.type.typeSupport,
                                           service.name);
        if (result != RCL_RET_OK) {
            return false;
        }
        service.entityInitialized = true;
        if (rclc_executor_add_service_with_context(
                &m_executor,
                &service.handle,
                service.request,
                service.response,
                service.callback,
                service.context) != RCL_RET_OK) {
            return false;
        }
    }

    bool synchronized = false;
    for (uint32_t i = 0U; i < INITIAL_TIME_SYNC_SAMPLES; ++i) {
        if (rmw_uros_sync_session(static_cast<int>(PING_TIMEOUT_MS)) == RMW_RET_OK) {
            synchronized = true;
        }
    }
    m_timeSynchronized      = synchronized;
    m_lastTimeSyncTimestamp = getTickMs();
    return true;
}

void MicroROS::destroyEntities()
{
    if (m_supportInitialized) {
        rmw_context_t *context = rcl_context_get_rmw_context(&m_support.context);
        if (context != nullptr) {
            rmw_uros_set_context_entity_destroy_session_timeout(context, 0);
        }
    }

    for (size_t i = m_serviceCount; i > 0U; --i) {
        ServiceEntity &service = m_services[i - 1U];
        if (service.entityInitialized) {
            const rcl_ret_t result = rcl_service_fini(&service.handle, &m_node);
            (void)result;
            service.entityInitialized = false;
        }
    }
    for (size_t i = m_subscriptionCount; i > 0U; --i) {
        SubscriptionEntity &subscription = m_subscriptions[i - 1U];
        if (subscription.entityInitialized) {
            const rcl_ret_t result =
                rcl_subscription_fini(&subscription.handle, &m_node);
            (void)result;
            subscription.entityInitialized = false;
        }
    }
    for (size_t i = m_publisherCount; i > 0U; --i) {
        PublisherEntity &publisher = m_publishers[i - 1U];
        if (publisher.entityInitialized) {
            const rcl_ret_t result =
                rcl_publisher_fini(&publisher.handle, &m_node);
            (void)result;
            publisher.entityInitialized = false;
        }
    }
    if (m_executorInitialized) {
        (void)rclc_executor_fini(&m_executor);
        m_executorInitialized = false;
    }
    if (m_nodeInitialized) {
        const rcl_ret_t result = rcl_node_fini(&m_node);
        (void)result;
        m_nodeInitialized = false;
    }
    if (m_supportInitialized) {
        (void)rclc_support_fini(&m_support);
        m_supportInitialized = false;
    }
    m_timeSynchronized      = false;
    m_lastTimeSyncTimestamp = 0U;
    if (runtimeOwner.load() == this) { microros_time_sync_reset(); }
}

void MicroROS::destroyMessages()
{
    for (size_t i = m_serviceCount; i > 0U; --i) {
        ServiceEntity &service = m_services[i - 1U];
        service.type.finiResponse(service.response);
        service.type.finiRequest(service.request);
    }
    for (size_t i = m_subscriptionCount; i > 0U; --i) {
        SubscriptionEntity &subscription = m_subscriptions[i - 1U];
        subscription.type.fini(subscription.message);
    }
    for (size_t i = m_publisherCount; i > 0U; --i) {
        PublisherEntity &publisher = m_publishers[i - 1U];
        publisher.type.fini(publisher.message);
    }
    m_serviceCount      = 0U;
    m_subscriptionCount = 0U;
    m_publisherCount    = 0U;
}

uint32_t MicroROS::getTickMs()
{
    return static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

void MicroROS::spinOnce()
{
    if (!m_initialized) {
        return;
    }

    switch (m_agentState.load()) {
        case STOPPED:
            m_agentState = WAITING;
            break;
        case WAITING:
            if ((getTickMs() - m_lastPingTimestamp) < AGENT_RETRY_PERIOD_MS) {
                break;
            }
            m_lastPingTimestamp = getTickMs();
            if (rmw_uros_ping_agent(PING_TIMEOUT_MS, PING_ATTEMPTS) ==
                RMW_RET_OK) {
                m_agentState = AVAILABLE;
            }
            break;
        case AVAILABLE:
            if (createEntities()) {
                m_lastPingTimestamp = getTickMs();
                m_agentState        = CONNECTED;
            } else {
                destroyEntities();
                m_agentState        = WAITING;
                m_lastPingTimestamp = getTickMs();
            }
            break;
        case CONNECTED: {
            if (m_executorInitialized) {
                const rcl_ret_t result = rclc_executor_spin_some(
                    &m_executor, RCL_MS_TO_NS(EXECUTOR_TIMEOUT_MS));
                if ((result != RCL_RET_OK) && (result != RCL_RET_TIMEOUT)) {
                    m_agentState = DISCONNECTED;
                    break;
                }
            }
            uint32_t now = getTickMs();
            if ((now - m_lastTimeSyncTimestamp) < TIME_SYNC_PERIOD_MS &&
                !microros_time_sync_pending() &&
                (now - m_lastPingTimestamp) >= AGENT_PING_PERIOD_MS) {
                if (rmw_uros_ping_agent(PING_TIMEOUT_MS, PING_ATTEMPTS) !=
                    RMW_RET_OK) {
                    m_agentState = DISCONNECTED;
                    break;
                }
                m_lastPingTimestamp = now;
            }
            break;
        }
        case DISCONNECTED:
            destroyEntities();
            m_agentState = WAITING;
            break;
    }
}

void MicroROS::run(void (*onCycle)())
{
    MicroROS *expected = nullptr;
    // 自定义传输和默认分配器均由底层库全局共享。
    if (!runtimeOwner.compare_exchange_strong(expected, this)) { return; }
    if (m_initialStream != nullptr) {
        while (!bindTransportImpl(*m_initialStream, "gsrl_node", "", true)) {
            vTaskDelay(pdMS_TO_TICKS(AGENT_RETRY_PERIOD_MS));
        }
    }
    if (!m_worker.attach()) { return; }
    while (true) {
        if (onCycle != nullptr) { m_worker.runCycle(onCycle); }
        m_worker.processOne(m_initialized ? 1U : (onCycle ? pdMS_TO_TICKS(100U) : portMAX_DELAY));
        spinOnce();
        if (m_publishRequested.exchange(false) && isConnected() && m_publishCallback != nullptr) {
            m_publishCallback(m_publishContext);
        }
        if (isConnected() && !microros_time_sync_pending() &&
            (getTickMs() - m_lastTimeSyncTimestamp) >= TIME_SYNC_PERIOD_MS) {
            m_lastTimeSyncTimestamp = getTickMs();
            (void)microros_time_sync_start(static_cast<int>(PING_TIMEOUT_MS));
        }
        // 等待同步响应期间仍可发布，每轮发布后只执行一段拟合。
        if (microros_time_sync_poll(!m_executorInitialized) == GSRL_TIME_SYNC_SUCCEEDED && isConnected()) {
            m_timeSynchronized  = true;
            m_lastPingTimestamp = getTickMs();
        }
    }
}

bool MicroROS::deinit()
{
    return m_worker.invoke([&] { return deinitImpl(); });
}

bool MicroROS::setPublishCallback(void (*callback)(void *), void *context)
{
    return m_worker.invoke([&] {
        m_publishCallback  = callback;
        m_publishContext   = context;
        m_publishRequested = false;
        return true;
    });
}

void MicroROS::requestPublish()
{
    m_publishRequested = true;
    m_worker.wake();
}

void MicroROS::requestPublishFromISR()
{
    m_publishRequested = true;
    m_worker.wakeFromISR();
}

bool MicroROS::deinitImpl()
{
    if (!unbindTransportImpl()) { return false; }
    m_publishCallback  = nullptr;
    m_publishContext   = nullptr;
    m_publishRequested = false;
    destroyMessages();
    return true;
}

MicroROS::AgentState MicroROS::getAgentState() const
{
    return m_agentState.load();
}

bool MicroROS::isConnected() const
{
    return m_agentState.load() == CONNECTED;
}

bool MicroROS::isTimeSynchronized() const
{
    return m_timeSynchronized.load();
}
