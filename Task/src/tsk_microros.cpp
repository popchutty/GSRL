/**
 ******************************************************************************
 * @file           : tsk_microros.cpp
 * @brief          : micro-ROS最小集成示例
 * @details        使用USBCDCByteStream连接micro-ROS Agent,
 *                 在/gsrl_demo话题上以1Hz发布一个std_msgs/Int32常量。
 *                 应用层只需替换话题与消息类型即可。
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */
/* Includes ------------------------------------------------------------------*/
#include "tsk_microros.h"

#include "FreeRTOS.h"
#include "task.h"

#if GSRL_ENABLE_MICROROS
#include "drv_usb_cdc.hpp"
#include "mid_microros.hpp"

#include <std_msgs/msg/int32.h>

/* Variables -----------------------------------------------------------------*/
namespace
{
    USBCDCByteStream usbStream;
    MicroROS microRos(usbStream);
    std_msgs__msg__Int32 message{};

    void updateDemo()
    {
        static TickType_t last = xTaskGetTickCount() - pdMS_TO_TICKS(1000U);
        const TickType_t now = xTaskGetTickCount();
        if (now - last < pdMS_TO_TICKS(1000U)) return;
        last = now;

        static bool ready = false;
        if (!ready) {
            ready = microRos.addPublisher("/gsrl_demo", message, GSRL_MICROROS_MESSAGE(std_msgs, Int32));
            message.data = 42;
        }
        if (ready) microRos.publish(message);
    }
}

#endif

extern "C" void microROS_main(void *argument)
{
    (void)argument;
    microRos.run(updateDemo);
    vTaskDelete(nullptr);
}
