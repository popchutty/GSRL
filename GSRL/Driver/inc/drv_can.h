/**
 ******************************************************************************
 * @file           : drv_can.h
 * @brief          : Header for drv_can.c file.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __DRV_CAN_H
#define __DRV_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "gsrl_common.h"
#include "can.h"
#include "cmsis_os.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief CAN接收消息结构体
 */
typedef struct
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
} can_rx_message_t;

/** Borrowed view of a validated CAN standard data frame. */
typedef struct
{
    uint32_t id;
    const uint8_t *data;
    size_t length;
} CAN_Standard_Data_Frame_View;

/**
 * @brief CAN通信接收处理回调函数类型定义
 * @param pRxMsg 接收数据结构体指针
 */
typedef void (*CAN_Call_Back)(can_rx_message_t *pRxMsg);

/**
 * @brief CAN通信处理结构体
 */
typedef struct
{
    CAN_HandleTypeDef *hcan;
    CAN_Call_Back rxCallbackFunction;
} CAN_Manage_Object_t;

/* Exported constants --------------------------------------------------------*/
extern osMessageQueueId_t canRxQueueHandle;
extern CAN_Manage_Object_t s_can_manage_objects[2]; // CAN管理对象

/* Exported macro ------------------------------------------------------------*/

/* Exported functions prototypes ---------------------------------------------*/
void CAN_Init(CAN_HandleTypeDef *hcan, CAN_Call_Back rxCallbackFunction);
/** Validate IDE/RTR/DLC and expose a hardware-independent payload view. */
bool CAN_Parse_Standard_Data_Frame(
    const can_rx_message_t *message,
    CAN_Standard_Data_Frame_View *frame);
/** Task-only asynchronous submission; HAL_BUSY means another driver sender owns TX. */
HAL_StatusTypeDef CAN_Send_Data(CAN_HandleTypeDef *hcan, const CAN_TxHeaderTypeDef *pTxHeader, const uint8_t *pTxData);

/** Start once without replacing the application's CAN_Init receive callback. */
HAL_StatusTypeDef CAN_Start(CAN_HandleTypeDef *hcan);
/** Cancel only the driver's outstanding timed-out synchronous transmission. */
HAL_StatusTypeDef CAN_Cancel_Pending_Tx(CAN_HandleTypeDef *hcan, uint32_t timeoutMs);
/** Task-only, waits for confirmed TX, aborts on timeout. All bus TX users must use
 * these driver APIs. TX completion interrupts must remain disabled for polling.
 * Concurrent callers receive HAL_BUSY. timeoutMs bounds this call, including
 * waiting for earlier asynchronous frames. Payload only needs DLC valid bytes.
 */
HAL_StatusTypeDef CAN_Send_Data_Wait(CAN_HandleTypeDef *hcan,
    const CAN_TxHeaderTypeDef *header, const uint8_t *data, uint32_t timeoutMs);

/* Defines -----------------------------------------------------------*/

#ifdef __cplusplus
}
#endif

#endif /* __DRV_CAN_H */
