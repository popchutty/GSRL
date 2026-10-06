#include "usbd_cdc_if.h"
#include "tsk_microros.h"
#include <assert.h>
#include <string.h>

USBD_HandleTypeDef hUsbDeviceFS;
static unsigned received, completed, rearmed, transmitted;
static uint8_t copied[4];

void gsrlMicroROSUSBReceive(const uint8_t *buffer, uint32_t length)
{
    assert(length == sizeof(copied));
    memcpy(copied, buffer, length);
    ++received;
}
void gsrlMicroROSUSBTransmitComplete(void) { ++completed; }
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *device, uint8_t *buffer)
{ (void)device; (void)buffer; return USBD_OK; }
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *device)
{
    (void)device;
    assert(received == 1U); /* Copy before the endpoint can overwrite its buffer. */
    ++rearmed;
    return USBD_OK;
}
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *device, uint8_t *buffer, uint16_t length)
{ (void)device; (void)buffer; (void)length; return USBD_OK; }
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *device)
{ (void)device; ++transmitted; return USBD_OK; }

int main(void)
{
    uint8_t data[] = {0x7e, 0x01, 0x02, 0x03};
    uint32_t length = sizeof(data);
    assert(USBD_Interface_fops_FS.Receive(data, &length) == USBD_OK);
    assert(received == 1U && rearmed == 1U);
    assert(memcmp(data, copied, length) == 0);
    assert(USBD_Interface_fops_FS.TransmitCplt(data, &length, 1U) == USBD_OK);
    assert(completed == 1U);
    assert(CDC_Transmit_FS(data, length) == USBD_FAIL);
    USBD_CDC_HandleTypeDef cdc = {0};
    hUsbDeviceFS.pClassData = &cdc;
    assert(CDC_Transmit_FS(data, length) == USBD_FAIL);
    hUsbDeviceFS.dev_state = USBD_STATE_CONFIGURED;
    cdc.TxState = 1U;
    assert(CDC_Transmit_FS(data, length) == USBD_BUSY);
    assert(transmitted == 0U);
    cdc.TxState = 0U;
    assert(CDC_Transmit_FS(data, length) == USBD_OK);
    assert(transmitted == 1U);
    return 0;
}
