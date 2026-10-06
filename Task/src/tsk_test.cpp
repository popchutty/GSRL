/**
 ******************************************************************************
 * @file           : tsk_test.cpp
 * @brief          : 测试任务
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */
/* Includes ------------------------------------------------------------------*/
#include "dvc_motor.hpp"
#include "dvc_remotecontrol.hpp"
#include "drv_uart.h"
#include "drv_can.h"

#if GSRL_ENABLE_MICROROS
#include "drv_usb_cdc.hpp"
#include "mid_microros.hpp"
#include "tsk_microros.h"
#include <std_msgs/msg/u_int32.h>
#define BOARD_1 1

namespace {
USBCDCDriver usbStream;
std_msgs__msg__UInt32 counterMessage{};
}

extern "C" void gsrlMicroROSUSBReceive(const uint8_t *buffer, uint32_t length)
{
    (void)usbStream.receiveFromISR(buffer, length);
}

extern "C" void gsrlMicroROSUSBTransmitComplete(void)
{
    usbStream.transmitCompleteFromISR();
}
#endif

/* Define --------------------------------------------------------------------*/
// PID
SimplePID::PIDParam param = {
    10.0f,  // Kp
    0.0f,   // Ki
    500.0f, // Kd
    10.0f,  // outputLimit
    0.0f    // intergralLimit
};
SimplePID myPID(SimplePID::PID_POSITION, param);
// Motor
MotorDM4310 motor(1, 0, 3.1415926f, 40, 15, &myPID);
// RemoteControl
DR16RemoteControl dr16;

/* Variables -----------------------------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/
extern "C" void dr16ITCallback(uint8_t *Buffer, uint16_t Length);
extern "C" void can1RxCallback(can_rx_message_t *pRxMsg);
inline void transmitMotorsControlData();

/* User code -----------------------------------------------------------------*/

/**
 * @brief 测试任务
 * @param argument 任务参数
 */
extern "C" void test_task(void *argument){
    (void)argument;
#if GSRL_ENABLE_MICROROS
    auto &ros = gsrlMicroROS();
    #if BOARD_1
    while (!ros.addPublisher("/gsrl/usb1/counter", counterMessage,
                            GSRL_MICROROS_MESSAGE(std_msgs, UInt32),
                            MicroROS::QOS_BEST_EFFORT)) {
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
    // Keep the existing ROS graph names; only the transport changes to USB CDC.
    while (!ros.bindTransport(usbStream, "gsrl_can1_example1")) {
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
    for (;;) {
        if (ros.isConnected() && ros.publish(counterMessage)) {
            ++counterMessage.data;
        }
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
    #else
        while (!ros.addSubscriber("/gsrl/usb2/counter", counterMessage,
                                GSRL_MICROROS_MESSAGE(std_msgs, UInt32),
                                MicroROS::QOS_BEST_EFFORT)) {
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
    // Keep the existing ROS graph names; only the transport changes to USB CDC.
    while (!ros.bindTransport(usbStream, "gsrl_can1_example2")) {
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
    for (;;) {
        if (ros.isConnected() && ros.publish(counterMessage)) {
            ++counterMessage.data;
        }
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
    #endif
#else
    CAN_Init(&hcan1, can1RxCallback);
    UART_Init(&huart3, dr16ITCallback, 36);            // 初始化DR16串口
    TickType_t taskLastWakeTime = xTaskGetTickCount(); // 获取任务开始时间
    while (1) {
        motor.openloopControl(0.0f);
        transmitMotorsControlData();
        vTaskDelayUntil(&taskLastWakeTime, 1); // 确保任务以定周期1ms运行
    }
#endif
}

/**
 * @brief DR16接收中断回调函数
 * @param Buffer 接收缓冲区
 * @param Length 接收数据长度
 */
extern "C" void dr16ITCallback(uint8_t *Buffer, uint16_t Length)
{
    dr16.receiveRxDataFromISR(Buffer);
}

extern "C" void can1RxCallback(can_rx_message_t *pRxMsg)
{
    motor.decodeCanRxMessageFromISR(pRxMsg);
}

/**
 * @brief 发送电机控制数据
 */
inline void transmitMotorsControlData()
{
    const uint8_t *data = motor.getMotorControlData();
    (void)CAN_Send_Data(&hcan1, motor.getMotorControlHeader(), data);
}
