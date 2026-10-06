#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
typedef struct { uint32_t TSR, IER; } CAN_TypeDef;
extern CAN_TypeDef fakeCan1, fakeCan2;
#define CAN1 (&fakeCan1)
#define CAN2 (&fakeCan2)
#define USE_CAN1
#define USE_CAN2
typedef struct { CAN_TypeDef *Instance; int State; } CAN_HandleTypeDef;
typedef struct { uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime; } CAN_TxHeaderTypeDef;
typedef CAN_TxHeaderTypeDef CAN_RxHeaderTypeDef;
typedef struct { uint32_t FilterMode, FilterScale, FilterIdHigh, FilterIdLow,
    FilterMaskIdHigh, FilterMaskIdLow, FilterFIFOAssignment, FilterActivation,
    SlaveStartFilterBank, FilterBank; } CAN_FilterTypeDef;
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
enum { CAN_FILTERMODE_IDMASK=0, CAN_FILTERSCALE_32BIT=0, CAN_FilterFIFO0=0,
    CAN_FILTER_ENABLE=1, CAN_IT_RX_FIFO0_MSG_PENDING=1, CAN_RX_FIFO0=0,
    HAL_CAN_STATE_LISTENING=2, CAN_IER_TMEIE=1, CAN_ID_STD=0,
    CAN_ID_EXT=4, CAN_RTR_DATA=0, CAN_RTR_REMOTE=2,
    CAN_TX_MAILBOX0=1, CAN_TX_MAILBOX1=2, CAN_TX_MAILBOX2=4,
    CAN_TSR_RQCP0=1, CAN_TSR_RQCP1=256, CAN_TSR_RQCP2=65536,
    CAN_TSR_TXOK0=2, CAN_TSR_TXOK1=512, CAN_TSR_TXOK2=131072 };
typedef void *osMessageQueueId_t;
typedef struct { const char *name; } osMessageQueueAttr_t;
typedef struct { int dummy; } StaticQueue_t;
typedef int BaseType_t;
#define pdFALSE 0
extern int fakeCriticalDepth;
#define taskENTER_CRITICAL() (++fakeCriticalDepth)
#define taskEXIT_CRITICAL() (--fakeCriticalDepth)
#define portYIELD_FROM_ISR(x) ((void)(x))
void *xQueueCreateStatic(unsigned, unsigned, uint8_t *, StaticQueue_t *);
int xQueueIsQueueFullFromISR(void *);
int xQueueReceiveFromISR(void *, void *, int *);
int xQueueSendToBackFromISR(void *, const void *, int *);
void vTaskDelay(unsigned);
uint32_t HAL_GetTick(void);
int HAL_CAN_GetState(CAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *, CAN_FilterTypeDef *);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *, const CAN_TxHeaderTypeDef *, const uint8_t *, uint32_t *);
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *, uint32_t);
uint32_t HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *, uint32_t, CAN_RxHeaderTypeDef *, uint8_t *);
