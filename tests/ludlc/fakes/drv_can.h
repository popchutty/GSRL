#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CAN_ID_STD 0U
#define CAN_ID_EXT 1U
#define CAN_RTR_DATA 0U
#define CAN_RTR_REMOTE 1U

typedef struct {
    int unused;
} CAN_HandleTypeDef;

typedef struct {
    uint32_t StdId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
} CAN_RxHeaderTypeDef;

typedef CAN_RxHeaderTypeDef CAN_TxHeaderTypeDef;

typedef struct {
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
} can_rx_message_t;

typedef struct {
    uint32_t id;
    const uint8_t *data;
    size_t length;
} CAN_Standard_Data_Frame_View;

typedef enum {
    HAL_OK = 0,
    HAL_ERROR = 1,
} HAL_StatusTypeDef;

static inline bool CAN_Parse_Standard_Data_Frame(
    const can_rx_message_t *message, CAN_Standard_Data_Frame_View *frame)
{
    if (!message || !frame || message->header.IDE != CAN_ID_STD ||
        message->header.RTR != CAN_RTR_DATA || message->header.DLC > 8U) {
        return false;
    }
    frame->id = message->header.StdId;
    frame->data = message->data;
    frame->length = message->header.DLC;
    return true;
}

static inline HAL_StatusTypeDef CAN_Send_Data_Wait(
    CAN_HandleTypeDef *can, const CAN_TxHeaderTypeDef *header,
    const uint8_t *data, uint32_t timeoutMs)
{
    (void)can;
    (void)header;
    (void)data;
    (void)timeoutMs;
    return HAL_ERROR;
}

