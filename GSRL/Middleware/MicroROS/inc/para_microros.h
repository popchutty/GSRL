/**
 ******************************************************************************
 * @file           : para_microros.h
 * @brief          : micro-ROS 参数与辅助宏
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

#include <rmw_microxrcedds_c/config.h>

/* Defines -------------------------------------------------------------------*/
#ifndef GSRL_MICROROS_MAX_PUBLISHERS
#define GSRL_MICROROS_MAX_PUBLISHERS RMW_UXRCE_MAX_PUBLISHERS
#elif GSRL_MICROROS_MAX_PUBLISHERS > RMW_UXRCE_MAX_PUBLISHERS
#error "GSRL_MICROROS_MAX_PUBLISHERS exceeds the configured RMW capacity"
#endif

#ifndef GSRL_MICROROS_MAX_SUBSCRIPTIONS
#define GSRL_MICROROS_MAX_SUBSCRIPTIONS RMW_UXRCE_MAX_SUBSCRIPTIONS
#elif GSRL_MICROROS_MAX_SUBSCRIPTIONS > RMW_UXRCE_MAX_SUBSCRIPTIONS
#error "GSRL_MICROROS_MAX_SUBSCRIPTIONS exceeds the configured RMW capacity"
#endif

#ifndef GSRL_MICROROS_MAX_SERVICES
#define GSRL_MICROROS_MAX_SERVICES RMW_UXRCE_MAX_SERVICES
#elif GSRL_MICROROS_MAX_SERVICES > RMW_UXRCE_MAX_SERVICES
#error "GSRL_MICROROS_MAX_SERVICES exceeds the configured RMW capacity"
#endif

#define GSRL_MICROROS_ALLOC_HEADER_SIZE             \
    ((sizeof(size_t) + (portBYTE_ALIGNMENT - 1U)) & \
     ~(size_t)portBYTE_ALIGNMENT_MASK)

#define GSRL_MICROROS_NANOSECONDS_PER_SECOND 1000000000LL
#define GSRL_MICROROS_NANOSECONDS_PER_TICK \
    (GSRL_MICROROS_NANOSECONDS_PER_SECOND / configTICK_RATE_HZ)

/** 从已包含的 ROS 2 C 消息头生成消息类型描述。 */
#define GSRL_MICROROS_MESSAGE(packageName, typeName)                         \
    MicroROS::MessageType                                                    \
    {                                                                        \
        ROSIDL_GET_MSG_TYPE_SUPPORT(packageName, msg, typeName),             \
            [](void *message) -> bool {                                      \
                return packageName##__msg__##typeName##__init(               \
                    static_cast<packageName##__msg__##typeName *>(message)); \
            },                                                               \
            [](void *message) {                                              \
                packageName##__msg__##typeName##__fini(                      \
                    static_cast<packageName##__msg__##typeName *>(message)); \
            }                                                                \
    }

/** 从已包含的 ROS 2 C 服务头生成服务类型描述。 */
#define GSRL_MICROROS_SERVICE(packageName, typeName)                          \
    MicroROS::ServiceType                                                     \
    {                                                                         \
        ROSIDL_GET_SRV_TYPE_SUPPORT(packageName, srv, typeName),              \
            [](void *request) -> bool {                                       \
                return packageName##__srv__##typeName##_Request__init(        \
                    static_cast<packageName##__srv__##typeName##_Request *>(  \
                        request));                                            \
            },                                                                \
            [](void *request) {                                               \
                packageName##__srv__##typeName##_Request__fini(               \
                    static_cast<packageName##__srv__##typeName##_Request *>(  \
                        request));                                            \
            },                                                                \
            [](void *response) -> bool {                                      \
                return packageName##__srv__##typeName##_Response__init(       \
                    static_cast<packageName##__srv__##typeName##_Response *>( \
                        response));                                           \
            },                                                                \
            [](void *response) {                                              \
                packageName##__srv__##typeName##_Response__fini(              \
                    static_cast<packageName##__srv__##typeName##_Response *>( \
                        response));                                           \
            }                                                                 \
    }
