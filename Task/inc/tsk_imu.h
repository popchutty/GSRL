#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
void imu_task(void *argument);
/** Gyroscope data-ready ISR hook; ignored until the IMU task is ready. */
void gsrlIMUDataReadyFromISR(void);
#ifdef __cplusplus
}
#endif
