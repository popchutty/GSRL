/**
 ******************************************************************************
 * @file           : drv_uart.h
 * @brief          : header file for drv_uart.c
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __DRV_UART_H
#define __DRV_UART_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "gsrl_common.h"
#include "usart.h"

/* Exported macro ------------------------------------------------------------*/
#define UART_BUFFER_SIZE 512 // UART接收缓冲区最大长度

/* Exported types ------------------------------------------------------------*/

/**
 * @brief UART通信接收处理回调函数类型定义
 * @param pRxData 接收数据指针
 * @param rxDataLength 接收数据长度
 */
typedef void (*UART_Call_Back)(uint8_t *pRxData, uint16_t rxDataLength);

/** @brief 串口 DMA 事件回调，在中断上下文执行。 */
typedef struct
{
    void (*receive)(void *context, uint16_t position, bool completed);
    void (*transmitComplete)(void *context);
    void (*error)(void *context);
} UART_EventCallbacks_t;

/**
 * @brief UART通信处理结构体
 */
typedef struct
{
    UART_HandleTypeDef *huart;
    uint8_t rxBuffer[UART_BUFFER_SIZE];
    uint16_t rxDataLimit;
    UART_Call_Back rxCallbackFunction;
    const UART_EventCallbacks_t *events;
    void *eventContext;
} UART_Manage_Object_t;

/* Exported variables --------------------------------------------------------*/
extern UART_Manage_Object_t s_uart_manage_objects[8]; // UART管理对象

/* Exported functions prototypes ---------------------------------------------*/
/** 在任务中独占空闲串口的中断通知。回调表和上下文须在释放前保持有效。 */
bool UART_RegisterEvents(UART_HandleTypeDef *huart, const UART_EventCallbacks_t *events, void *context);
/** 在任务中停止收发后释放通知，仅注册者可释放。 */
void UART_UnregisterEvents(UART_HandleTypeDef *huart, void *context);
/** 检查收发两路 DMA 是否均为普通模式。 */
bool UART_HasNormalDMA(const UART_HandleTypeDef *huart);
/** 注册者使用自己的 DMA 缓冲区接收，任务和接收中断均可调用。 */
HAL_StatusTypeDef UART_ReceiveDMA(UART_HandleTypeDef *huart, const void *context, uint8_t *buffer, uint16_t size);
/** 启动异步发送。已注册的串口须传入注册上下文，普通发送传 NULL。 */
HAL_StatusTypeDef UART_TransmitDMA(UART_HandleTypeDef *huart, const void *context, uint8_t *buffer, uint16_t size);
/** 注册者在任务中同步中止发送，或中止双向传输。 */
HAL_StatusTypeDef UART_AbortTransmitDMA(UART_HandleTypeDef *huart, const void *context);
HAL_StatusTypeDef UART_AbortDMA(UART_HandleTypeDef *huart, const void *context);
void UART_Init(UART_HandleTypeDef *huart, UART_Call_Back rxCallbackFunction, uint16_t rxDataLimit);
void UART_Reinit(UART_HandleTypeDef *huart);
HAL_StatusTypeDef UART_Send_Data(UART_HandleTypeDef *huart, uint8_t *pTxData, uint16_t txDataLength);

/* Defines -------------------------------------------------------------------*/

#ifdef __cplusplus
}
#endif

#endif /* __DRV_UART_H */
