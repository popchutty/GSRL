#include "drv_can.h"
#include <assert.h>
#include <string.h>

CAN_TypeDef fakeCan1, fakeCan2;
int fakeCriticalDepth;
static uint32_t ticks, pending;
static int txMode, legacyRx;
static bool abortStuck;
static uint8_t sent[8];
void *xQueueCreateStatic(unsigned n, unsigned size, uint8_t *buffer, StaticQueue_t *q)
{ assert(n == 16 && size == sizeof(can_rx_message_t) && buffer); return q; }
int xQueueIsQueueFullFromISR(void *q) { assert(q); return 0; }
int xQueueReceiveFromISR(void *q, void *p, int *w) { (void)q; (void)p; (void)w; return 1; }
int xQueueSendToBackFromISR(void *q, const void *p, int *w) { assert(q && p && w); return 1; }
void vTaskDelay(unsigned delay) { ticks += delay; }
uint32_t HAL_GetTick(void) { return ticks; }
int HAL_CAN_GetState(CAN_HandleTypeDef *h) { return h->State; }
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *h)
{ assert(canRxQueueHandle && fakeCriticalDepth == 0); h->State = HAL_CAN_STATE_LISTENING; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h, CAN_FilterTypeDef *f)
{ (void)h; (void)f; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h, uint32_t bits)
{ (void)h; (void)bits; assert(canRxQueueHandle); return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, const CAN_TxHeaderTypeDef *header,
                                      const uint8_t *data, uint32_t *mailbox)
{
    assert(header && data && mailbox);
    *mailbox = CAN_TX_MAILBOX0;
    memcpy(sent, data, 8);
    pending = txMode == 1 ? CAN_TX_MAILBOX0 : 0;
    h->Instance->TSR = txMode == 0 ? CAN_TSR_TXOK0 : 0;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *h, uint32_t mailbox)
{ (void)h; (void)mailbox; if (!abortStuck) pending = 0; return HAL_OK; }
uint32_t HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef *h, uint32_t mailbox)
{ (void)h; return pending & mailbox; }
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t fifo,
                                      CAN_RxHeaderTypeDef *header, uint8_t *data)
{ (void)h; (void)fifo; memset(header, 0, sizeof(*header)); header->DLC=1; data[0]=42; return HAL_OK; }
extern void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *);
static void legacy(can_rx_message_t *message) { assert(message->data[0] == 42); ++legacyRx; }

int main(void)
{
    CAN_Standard_Data_Frame_View view;
    can_rx_message_t message = {0};
    message.header.StdId = 0x701U;
    message.header.DLC = 2U;
    message.data[0] = 42U;
    assert(CAN_Parse_Standard_Data_Frame(&message, &view));
    assert(view.id == 0x701U && view.length == 2U && view.data[0] == 42U);
    message.header.IDE = 1U;
    assert(!CAN_Parse_Standard_Data_Frame(&message, &view));
    assert(view.data == NULL && view.length == 0U);
    message.header.IDE = CAN_ID_STD;
    message.header.RTR = CAN_RTR_REMOTE;
    assert(!CAN_Parse_Standard_Data_Frame(&message, &view));
    message.header.RTR = CAN_RTR_DATA;
    message.header.StdId = 0x800U;
    assert(!CAN_Parse_Standard_Data_Frame(&message, &view));
    message.header.StdId = 0x701U;
    message.header.DLC = 9U;
    assert(!CAN_Parse_Standard_Data_Frame(&message, &view));
    assert(!CAN_Parse_Standard_Data_Frame(NULL, &view));
    assert(!CAN_Parse_Standard_Data_Frame(&message, NULL));

    CAN_HandleTypeDef bus = {CAN1, 0};
    CAN_Init(&bus, legacy);
    assert(CAN_Start(&bus) == HAL_OK);
    HAL_CAN_RxFifo0MsgPendingCallback(&bus);
    assert(legacyRx == 1);

    CAN_TxHeaderTypeDef header = {0}; header.DLC = 1;
    uint8_t byte = 7;
    assert(CAN_Send_Data(&bus, &header, &byte) == HAL_OK);
    assert(sent[0] == 7 && sent[1] == 0 && sent[7] == 0);
    assert(CAN_Send_Data_Wait(&bus, &header, &byte, 10) == HAL_OK);
    txMode = 2;
    assert(CAN_Send_Data_Wait(&bus, &header, &byte, 10) == HAL_ERROR);
    txMode = 1; abortStuck = true;
    assert(CAN_Send_Data_Wait(&bus, &header, &byte, 10) == HAL_TIMEOUT);
    assert(ticks == 10);
    assert(CAN_Send_Data(&bus, &header, &byte) == HAL_BUSY);
    assert(CAN_Cancel_Pending_Tx(&bus, 5) == HAL_TIMEOUT);
    assert(ticks == 15);
    abortStuck = false;
    assert(CAN_Cancel_Pending_Tx(&bus, 5) == HAL_OK);
    txMode = 0;
    assert(CAN_Send_Data_Wait(&bus, &header, &byte, 10) == HAL_OK);
    assert(CAN_Send_Data(NULL, &header, &byte) == HAL_ERROR);
    assert(fakeCriticalDepth == 0);
}
