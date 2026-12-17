#pragma once

#include <stdint.h>

#ifdef __cplusplus
class MicroROS;
/** Shared service; callable from RTOS tasks after scheduler startup. */
MicroROS &gsrlMicroROS();
extern "C" {
#endif
void microROS_main(void *argument);
/** Notify feedback publication after IMU attitude solving (task context only). */
void gsrlMicroROSIMUUpdated(void);
/** 云台编码器更新后通知 micro-ROS 发布关节反馈（中断上下文可调用）。 */
void gsrlMicroROSEncoderUpdated(void);
/** Gimbal diagnostics for debugger inspection. Durations are RTOS ticks;
 * counters wrap modulo 2^32 and are cumulative, not per-second rates.
 */
typedef struct {
    uint32_t imuUpdates;
    uint32_t feedbackAttempts;
    uint32_t feedbackFailures;
    uint32_t feedbackLastTicks;
    uint32_t feedbackMaxTicks;
    uint32_t slowLastTicks;
    uint32_t slowMaxTicks;
    uint32_t usbWrites;
    uint32_t usbBytes;
    uint32_t usbWaitMs;
    uint32_t usbFailures;
} GSRLMicroROSDiagnostics;
extern volatile GSRLMicroROSDiagnostics gsrlMicroROSDiagnostics;
#ifdef __cplusplus
}
#endif
