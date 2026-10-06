#pragma once

#include <stdint.h>

#ifdef __cplusplus
class MicroROS;
/** Shared service; callable from RTOS tasks after scheduler startup. */
MicroROS &gsrlMicroROS();
extern "C" {
#endif
void microROS_main(void *argument);
/** USB CDC ISR hooks; available when GSRL_ENABLE_MICROROS is enabled. */
void gsrlMicroROSUSBReceive(const uint8_t *buffer, uint32_t length);
void gsrlMicroROSUSBTransmitComplete(void);
#ifdef __cplusplus
}
#endif
