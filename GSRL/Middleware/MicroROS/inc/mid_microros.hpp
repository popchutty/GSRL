/**
 ******************************************************************************
 * @file           : mid_microros.hpp
 * @brief          : micro-ROS middleware wrapper
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */

/* Define to prevent recursive inclusion -------------------------------------*/
#pragma once

/* Includes ------------------------------------------------------------------*/
#include "mid_byte_stream.hpp"
#include "para_microros.h"
#include "mid_microros_worker.hpp"

#include <cstddef>
#include <cstdint>

#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rosidl_runtime_c/message_type_support_struct.h>
#include <rosidl_runtime_c/service_type_support_struct.h>
#include <rosidl_typesupport_interface/macros.h>

struct uxrCustomTransport;

/* Exported types ------------------------------------------------------------*/

/**
 * @brief micro-ROS 节点封装
 * @details 类内部管理节点、执行器、Publisher、Subscription、Service 及断线重建。
 * 应用层只持有消息对象，无需操作 rcl/rclc 实体。
 */
class MicroROS
{
public:
    enum AgentState : uint8_t {
        STOPPED,
        WAITING,
        AVAILABLE,
        CONNECTED,
        DISCONNECTED,
    };

    enum QoS : uint8_t {
        QOS_DEFAULT,
        QOS_BEST_EFFORT,
    };

    struct MessageType {
        const rosidl_message_type_support_t *typeSupport;
        bool (*init)(void *message);
        void (*fini)(void *message);
    };

    struct ServiceType {
        const rosidl_service_type_support_t *typeSupport;
        bool (*initRequest)(void *request);
        void (*finiRequest)(void *request);
        bool (*initResponse)(void *response);
        void (*finiResponse)(void *response);
    };

    using SubscriptionCallback = rclc_subscription_callback_with_context_t;
    using ServiceCallback = rclc_service_callback_with_context_t;

    MicroROS();
    ~MicroROS();

    /** Task-only synchronous call. run() must execute in a dedicated RTOS task.
     * Equivalent to bindTransport(); rebinding preserves registered ROS entities.
     * Stream must remain alive until a successful switch/unbind has returned.
     */
    bool init(
        ByteStream &stream,
        const char *nodeName = "gsrl_node",
        const char *nodeNamespace = "",
        bool transportFraming = true);

    bool bindTransport(
        ByteStream &stream,
        const char *nodeName = "gsrl_node",
        const char *nodeNamespace = "",
        bool transportFraming = true);

    /** Stop IO but keep registrations for the next binding. */
    bool unbindTransport();

    /** 注册 Publisher；消息对象由本类初始化并用于后续 publish(message)。 */
    template <typename Message>
    bool addPublisher(
        const char *topic,
        Message &message,
        const MessageType &type,
        QoS qos = QOS_DEFAULT)
    {
        return m_worker.invoke([&] {
            return addPublisherImpl(topic, &message, type, qos);
        });
    }

    /** 注册 Subscription；收到数据时回调获得 message 和 context。 */
    template <typename Message>
    bool addSubscription(
        const char *topic,
        Message &message,
        const MessageType &type,
        SubscriptionCallback callback,
        void *context = nullptr,
        QoS qos = QOS_DEFAULT)
    {
        return m_worker.invoke([&] {
            return addSubscriptionImpl(
                topic, &message, type, callback, context, qos);
        });
    }

    /** 注册 Service；请求、响应对象由本类管理其初始化和释放。 */
    template <typename Request, typename Response>
    bool addService(
        const char *service,
        Request &request,
        Response &response,
        const ServiceType &type,
        ServiceCallback callback,
        void *context = nullptr,
        QoS qos = QOS_DEFAULT)
    {
        return m_worker.invoke([&] {
            return addServiceImpl(
                service, &request, &response, type, callback, context, qos);
        });
    }

    /** 发布已通过 addPublisher 注册的消息对象。 */
    template <typename Message>
    bool publish(const Message &message)
    {
        return m_worker.invoke([&] { return publishImpl(&message); }, true);
    }

    /** Permanent worker loop. Exactly one active instance is supported by RMW.
     * Instance and registered message/topic/context storage must outlive the task.
     * A duplicate run() returns immediately. Never call APIs from interrupts.
     */
    void run();
    /** Clear registrations and unbind, leaving the worker available for reuse. */
    bool deinit();

    AgentState getAgentState() const;
    bool isConnected() const;
    bool isTimeSynchronized() const;

    MicroROS(const MicroROS &) = delete;
    MicroROS &operator=(const MicroROS &) = delete;

private:
    void spinOnce();
    bool bindTransportImpl(ByteStream &stream, const char *nodeName,
                           const char *nodeNamespace, bool transportFraming);
    bool unbindTransportImpl();
    void deinitImpl();
    void rebuildEntities();
    struct PublisherEntity {
        const char *topic;
        void *message;
        MessageType type;
        QoS qos;
        rcl_publisher_t handle;
        bool entityInitialized;
    };

    struct SubscriptionEntity {
        const char *topic;
        void *message;
        MessageType type;
        SubscriptionCallback callback;
        void *context;
        QoS qos;
        rcl_subscription_t handle;
        bool entityInitialized;
    };

    struct ServiceEntity {
        const char *name;
        void *request;
        void *response;
        ServiceType type;
        ServiceCallback callback;
        void *context;
        QoS qos;
        rcl_service_t handle;
        bool entityInitialized;
    };

    bool addPublisherImpl(
        const char *topic,
        void *message,
        const MessageType &type,
        QoS qos);
    bool addSubscriptionImpl(
        const char *topic,
        void *message,
        const MessageType &type,
        SubscriptionCallback callback,
        void *context,
        QoS qos);
    bool addServiceImpl(
        const char *service,
        void *request,
        void *response,
        const ServiceType &type,
        ServiceCallback callback,
        void *context,
        QoS qos);
    bool publishImpl(const void *message);
    bool initRuntime(
        const char *nodeName,
        const char *nodeNamespace,
        bool transportFraming);
    bool initializeTransport();
    bool openTransport();
    bool closeTransport();
    size_t writeTransport(
        const uint8_t *buffer,
        size_t length,
        bool &error);
    size_t readTransport(
        uint8_t *buffer,
        size_t length,
        uint32_t timeoutMs,
        bool &error);
    static bool transportOpen(struct uxrCustomTransport *transport);
    static bool transportClose(struct uxrCustomTransport *transport);
    static size_t transportWrite(
        struct uxrCustomTransport *transport,
        const uint8_t *buffer,
        size_t length,
        uint8_t *error);
    static size_t transportRead(
        struct uxrCustomTransport *transport,
        uint8_t *buffer,
        size_t length,
        int timeoutMs,
        uint8_t *error);
    bool createEntities();
    void destroyEntities();
    void destroyMessages();
    static uint32_t getTickMs();

    MicroROSWorker m_worker;
    ByteStream *m_stream;
    char m_nameStorage[64]{};
    char m_namespaceStorage[128]{};
    const char *m_nodeName;
    const char *m_nodeNamespace;
    rcl_allocator_t m_allocator;
    rclc_support_t m_support;
    rcl_node_t m_node;
    rclc_executor_t m_executor;
    PublisherEntity m_publishers[GSRL_MICROROS_MAX_PUBLISHERS];
    SubscriptionEntity m_subscriptions[GSRL_MICROROS_MAX_SUBSCRIPTIONS];
    ServiceEntity m_services[GSRL_MICROROS_MAX_SERVICES];
    size_t m_publisherCount;
    size_t m_subscriptionCount;
    size_t m_serviceCount;
    std::atomic<AgentState> m_agentState;
    uint32_t m_lastPingTimestamp;
    bool m_initialized;
    bool m_supportInitialized;
    bool m_nodeInitialized;
    bool m_executorInitialized;
    std::atomic<bool> m_timeSynchronized;
};
