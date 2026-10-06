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
    while (!gimbal.m_isInitComplete) {
        vTaskDelay(1);
    }
    TickType_t taskLastWakeTime = xTaskGetTickCount(); // 初始化完成后再取基准
    while (1) {
        gimbal.imuGetYawAngleLoop();
        vTaskDelayUntil(&taskLastWakeTime, 1);
    }
}

