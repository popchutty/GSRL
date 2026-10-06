/**
 ******************************************************************************
 * @file           : drv_can.c
 * @brief          : CAN driver
 *                   Contains CAN initialization related functions,
 *                   CAN receive interrupt callback function
 *                   Use queue to save received data when using FreeRTOS,
 *                   otherwise use global variables
 *                   CAN驱动
 *                   包含CAN初始化相关函数，CAN接收中断回调函数
 *                   使用FreeRTOS时使用队列保存接收数据，否则使用全局变量
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */
/* Includes ------------------------------------------------------------------*/
#include "drv_can.h"
#include "queue.h"
#include "task.h"
#include <string.h>

/* Typedef -----------------------------------------------------------*/

/* Define ------------------------------------------------------------*/
osMessageQueueId_t canRxQueueHandle;
const osMessageQueueAttr_t canRxQueue_attributes = {
    .name = "canRxQueue"};

/* Macro -------------------------------------------------------------*/

/* Variables ---------------------------------------------------------*/
CAN_Manage_Object_t s_can_manage_objects[2] = {0};   // CAN管理对象
typedef struct {
    bool busy;
    bool starting;
    uint32_t pendingMailbox;
} CAN_Stream_State;
static CAN_Stream_State streamState[2] = {0};
static StaticQueue_t rxQueueStorage;
static uint8_t rxQueueBuffer[16U * sizeof(can_rx_message_t)];

/**
 * @brief CAN管理实例数组
 * @note 根据board_config.h中的宏定义配置决定使用的CAN实例
 */
static CAN_TypeDef *const canInstances[2] = {
#ifdef USE_CAN1
    CAN1,
#endif
#ifdef USE_CAN2
    CAN2
#endif
};

/* Function prototypes -----------------------------------------------*/
static HAL_StatusTypeDef can_all_pass_filter_init(CAN_HandleTypeDef *hcan);

/* User code ---------------------------------------------------------*/

/**
 * @brief 获取CAN对象
 * @param hcan CAN句柄
 * @return CAN管理对象指针
 */
static CAN_Manage_Object_t *CAN_Get_Object(CAN_HandleTypeDef *hcan)
{
    if (hcan == NULL) return NULL;
    for (int i = 0; i < 2; i++) {
        if (hcan->Instance != NULL && hcan->Instance == canInstances[i]) {
            return &s_can_manage_objects[i];
        }
    }
    return NULL;
}

/**
 * @brief 初始化CAN，注册回调函数，并启动CAN
 * @param hcan CAN句柄
 * @param rxCallbackFunction 处理回调函数
 */
void CAN_Init(CAN_HandleTypeDef *hcan, CAN_Call_Back rxCallbackFunction)
{
    // 找到对应的CAN管理对象并设置参数
    CAN_Manage_Object_t *can_obj = CAN_Get_Object(hcan);
    if (can_obj == NULL) return;

    can_obj->hcan               = hcan;
    can_obj->rxCallbackFunction = rxCallbackFunction;

    (void)CAN_Start(hcan);
}

bool CAN_Parse_Standard_Data_Frame(
    const can_rx_message_t *message,
    CAN_Standard_Data_Frame_View *frame)
{
    if (frame != NULL) {
        frame->id = 0U;
        frame->data = NULL;
        frame->length = 0U;
    }
    if (message == NULL || frame == NULL ||
        message->header.IDE != CAN_ID_STD ||
        message->header.RTR != CAN_RTR_DATA ||
        message->header.StdId > 0x7FFU ||
        message->header.DLC > sizeof(message->data)) {
        return false;
    }
    frame->id = message->header.StdId;
    frame->data = message->data;
    frame->length = message->header.DLC;
    return true;
}

/**
 * @brief CAN发送消息
 * @param hcan CAN句柄
 * @param pTxHeader 发送帧头指针
 * @param pTxData 发送数据指针
 * @return halsatus
 */
HAL_StatusTypeDef CAN_Send_Data(CAN_HandleTypeDef *hcan, const CAN_TxHeaderTypeDef *pTxHeader, const uint8_t *pTxData)
{
    CAN_Manage_Object_t *object = CAN_Get_Object(hcan);
    if (!object || !pTxHeader || !pTxData || pTxHeader->DLC > 8U) return HAL_ERROR;
    CAN_Stream_State *state = &streamState[object - s_can_manage_objects];
    uint8_t frame[8] = {0};
    memcpy(frame, pTxData, pTxHeader->DLC);
    uint32_t mailbox;
    taskENTER_CRITICAL();
    HAL_StatusTypeDef result = HAL_BUSY;
    if (!state->busy && !state->starting && (state->pendingMailbox == 0U ||
        HAL_CAN_IsTxMessagePending(hcan, state->pendingMailbox) == 0U)) {
        state->pendingMailbox = 0U;
        result = HAL_CAN_AddTxMessage(hcan, pTxHeader, frame, &mailbox);
    }
    taskEXIT_CRITICAL();
    return result;
}

/**
 * @brief 初始化CAN全通过滤器
 *        Initalize CAN all-pass filter
 * @param None
 * @retval None
 */
static HAL_StatusTypeDef can_all_pass_filter_init(CAN_HandleTypeDef *hcan)
{
    CAN_FilterTypeDef can_filter_st    = {0}; // 全通过滤器
    can_filter_st.FilterMode           = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale          = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh         = 0x0000;
    can_filter_st.FilterIdLow          = 0x0000;
    can_filter_st.FilterMaskIdHigh     = 0x0000;
    can_filter_st.FilterMaskIdLow      = 0x0000;
    can_filter_st.FilterFIFOAssignment = CAN_FilterFIFO0;
    can_filter_st.FilterActivation     = CAN_FILTER_ENABLE;
    can_filter_st.SlaveStartFilterBank = 14;

    if (hcan->Instance == CAN1) {
        can_filter_st.FilterBank = 0;
    } else if (hcan->Instance == CAN2) {
        can_filter_st.FilterBank = 14;
    } else {
        return HAL_ERROR;
    }

    return HAL_CAN_ConfigFilter(hcan, &can_filter_st);
}

HAL_StatusTypeDef CAN_Start(CAN_HandleTypeDef *hcan)
{
    CAN_Manage_Object_t *object = CAN_Get_Object(hcan);
    if (!object) return HAL_ERROR;
    CAN_Stream_State *state = &streamState[object - s_can_manage_objects];
    // Establish the receive queue BEFORE enabling hardware interrupts.
    taskENTER_CRITICAL();
    if (state->starting || state->busy) { taskEXIT_CRITICAL(); return HAL_BUSY; }
    state->starting = true;
    if (canRxQueueHandle == NULL) {
        canRxQueueHandle = xQueueCreateStatic(16U, sizeof(can_rx_message_t),
                                             rxQueueBuffer, &rxQueueStorage);
    }
    object->hcan = hcan;
    taskEXIT_CRITICAL();
    // HAL_CAN_Start polls hardware with a tick timeout; interrupts must run.
    HAL_StatusTypeDef result = HAL_OK;
    if (HAL_CAN_GetState(hcan) != HAL_CAN_STATE_LISTENING) {
        result = can_all_pass_filter_init(hcan);
        if (result == HAL_OK) result = HAL_CAN_Start(hcan);
    }
    if (result == HAL_OK) {
        result = HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    }
    taskENTER_CRITICAL();
    state->starting = false;
    taskEXIT_CRITICAL();
    return result;
}

HAL_StatusTypeDef CAN_Cancel_Pending_Tx(CAN_HandleTypeDef *hcan, uint32_t timeoutMs)
{
    CAN_Manage_Object_t *object = CAN_Get_Object(hcan);
    if (!object) return HAL_ERROR;
    CAN_Stream_State *state = &streamState[object - s_can_manage_objects];
    taskENTER_CRITICAL();
    if (state->busy || state->starting) { taskEXIT_CRITICAL(); return HAL_BUSY; }
    state->busy = true;
    taskEXIT_CRITICAL();
    HAL_StatusTypeDef result = HAL_OK;
    if (state->pendingMailbox != 0U) {
        (void)HAL_CAN_AbortTxRequest(hcan, state->pendingMailbox);
        const uint32_t start = HAL_GetTick();
        while (HAL_CAN_IsTxMessagePending(hcan, state->pendingMailbox) != 0U) {
            if ((HAL_GetTick() - start) >= timeoutMs) { result = HAL_TIMEOUT; break; }
            vTaskDelay(1U);
        }
        if (result == HAL_OK) state->pendingMailbox = 0U;
    }
    taskENTER_CRITICAL();
    state->busy = false;
    taskEXIT_CRITICAL();
    return result;
}

HAL_StatusTypeDef CAN_Send_Data_Wait(CAN_HandleTypeDef *hcan,
    const CAN_TxHeaderTypeDef *header, const uint8_t *data, uint32_t timeoutMs)
{
    CAN_Manage_Object_t *object = CAN_Get_Object(hcan);
    if (!object || !header || !data || header->DLC > 8U ||
        (hcan->Instance->IER & CAN_IER_TMEIE) != 0U) return HAL_ERROR;
    CAN_Stream_State *state = &streamState[object - s_can_manage_objects];
    taskENTER_CRITICAL();
    if (state->busy || state->starting) { taskEXIT_CRITICAL(); return HAL_BUSY; }
    state->busy = true;
    taskEXIT_CRITICAL();

    const uint32_t start = HAL_GetTick();
    HAL_StatusTypeDef result = HAL_TIMEOUT;
    uint8_t frame[8] = {0};
    memcpy(frame, data, header->DLC);
    // Drain a previous timeout before admitting another frame. Blocking other
    // driver senders also prevents reuse of our mailbox before TXOK is sampled.
    if (state->pendingMailbox != 0U) {
        (void)HAL_CAN_AbortTxRequest(hcan, state->pendingMailbox);
    }
    while (HAL_CAN_IsTxMessagePending(hcan,
            CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2) != 0U) {
        if ((HAL_GetTick() - start) >= timeoutMs) goto done;
        vTaskDelay(1U);
    }
    state->pendingMailbox = 0U;
    if ((HAL_GetTick() - start) >= timeoutMs) goto done;
    hcan->Instance->TSR = CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2;
    result = HAL_CAN_AddTxMessage(hcan, header, frame, &state->pendingMailbox);
    if (result != HAL_OK) { state->pendingMailbox = 0U; goto done; }
    while (HAL_CAN_IsTxMessagePending(hcan, state->pendingMailbox) != 0U) {
        if ((HAL_GetTick() - start) >= timeoutMs) {
            (void)HAL_CAN_AbortTxRequest(hcan, state->pendingMailbox);
            result = HAL_TIMEOUT;
            goto done;
        }
        vTaskDelay(1U);
    }
    const uint32_t txOk = state->pendingMailbox == CAN_TX_MAILBOX0 ? CAN_TSR_TXOK0
                       : state->pendingMailbox == CAN_TX_MAILBOX1 ? CAN_TSR_TXOK1
                                                                 : CAN_TSR_TXOK2;
    result = (hcan->Instance->TSR & txOk) != 0U ? HAL_OK : HAL_ERROR;
    state->pendingMailbox = 0U;
done:
    taskENTER_CRITICAL();
    state->busy = false;
    taskEXIT_CRITICAL();
    return result;
}

/**
 * @brief HAL库CAN中断回调函数
 *        HAL library CAN interrupt callback function
 * @param hcan CAN句柄
 * @retval None
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    can_rx_message_t s_rx_msg;
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &s_rx_msg.header, s_rx_msg.data) == HAL_OK) {

        // 1. 使用队列保存接收数据（保持原有功能）
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        if (canRxQueueHandle != NULL) {
            if (xQueueIsQueueFullFromISR(canRxQueueHandle)) // 队列满,移除最早的数据
            {
                can_rx_message_t s_dummy_msg;
                xQueueReceiveFromISR(canRxQueueHandle, &s_dummy_msg, &xHigherPriorityTaskWoken);
            }
            // 写入新数据
            xQueueSendToBackFromISR(canRxQueueHandle, &s_rx_msg, &xHigherPriorityTaskWoken);
        }

        // 2. 调用注册的回调函数（新增功能）
        CAN_Manage_Object_t *can_obj = CAN_Get_Object(hcan);
        if (can_obj != NULL && can_obj->rxCallbackFunction != NULL) {
            can_obj->rxCallbackFunction(&s_rx_msg);
        }

        // 重新发起调度
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}
