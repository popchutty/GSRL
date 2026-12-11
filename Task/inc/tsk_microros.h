/**
 ******************************************************************************
 * @file           : tsk_microros.h
 * @brief          : micro-ROS任务接口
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

#ifndef GSRL_ENABLE_MICROROS
#define GSRL_ENABLE_MICROROS 0
#endif

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 维护与代理的连接，并周期发布示例计数。 */
void microROS_main(void *argument);

#ifdef __cplusplus
}
#endif
