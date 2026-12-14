/**
 ******************************************************************************
 * @file           : tsk_imu.cpp
 * @brief          : IMU任务
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */
/* Includes ------------------------------------------------------------------*/
#include "crt_gimbal.hpp"
#include "tsk_imu.h"
#include "tsk_microros.h"

#include <atomic>

namespace
{
    constexpr uint32_t IMU_UPDATE_RATE_HZ             = 1000U;
    constexpr uint32_t MICROROS_PUBLISH_TRIGGER_HZ    = 1000U;
    static_assert(MICROROS_PUBLISH_TRIGGER_HZ <= IMU_UPDATE_RATE_HZ);

    std::atomic<TaskHandle_t> imuTaskHandle{nullptr};
}

extern "C" void gsrlIMUDataReadyFromISR(void)
{
    const TaskHandle_t task = imuTaskHandle.load();
    if (task == nullptr) {
        return;
    }
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(task, &woken);
    portYIELD_FROM_ISR(woken);
}

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin == INT1_GYRO_Pin) {
        gsrlIMUDataReadyFromISR();
    }
}

/* Typedef -------------------------------------------------------------------*/

/* Define --------------------------------------------------------------------*/

/* Macro ---------------------------------------------------------------------*/

/* Variables -----------------------------------------------------------------*/
extern Gimbal gimbal;
extern BMI088 imu;
// extern IMU imu;

/* Function prototypes -------------------------------------------------------*/

/* User code -----------------------------------------------------------------*/

extern "C" void imu_task(void *argument)
{
    (void)argument;
    while (!gimbal.m_isInitComplete) {
        vTaskDelay(1);
    }
    imuTaskHandle.store(xTaskGetCurrentTaskHandle());
    uint32_t publishPhase = 0U;
    while (1) {
        // Coalesce pending interrupts; retain polling if DRDY stops arriving.
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2U));
        gimbal.imuGetYawAngleLoop();
        ++gsrlMicroROSDiagnostics.imuUpdates;
        publishPhase += MICROROS_PUBLISH_TRIGGER_HZ;
        if (publishPhase >= IMU_UPDATE_RATE_HZ) {
            publishPhase -= IMU_UPDATE_RATE_HZ;
            gsrlMicroROSIMUUpdated();
        }
    }
}
