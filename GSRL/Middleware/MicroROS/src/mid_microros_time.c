#include "FreeRTOS.h"
#include "para_microros.h"
#include "task.h"

#include <stdint.h>
#include <time.h>

#if defined(__GNUC__)
__attribute__((weak))
#endif
int clock_gettime(int clock_id, struct timespec *time_point)
{
    (void)clock_id;
    if (time_point == NULL) {
        return -1;
    }

    TimeOut_t current_time = {0};
    vTaskSetTimeOutState(&current_time);
    uint64_t tick_count = (uint64_t)current_time.xTimeOnEntering;
    if (sizeof(TickType_t) < sizeof(uint64_t)) {
        const uint32_t tick_bits = (uint32_t)(sizeof(TickType_t) * 8U);
        tick_count +=
            (uint64_t)current_time.xOverflowCount * (UINT64_C(1) << tick_bits);
    }
    const int64_t nanoseconds =
        (int64_t)tick_count * GSRL_MICROROS_NANOSECONDS_PER_TICK;

    time_point->tv_sec =
        (time_t)(nanoseconds / GSRL_MICROROS_NANOSECONDS_PER_SECOND);
    time_point->tv_nsec =
        (long)(nanoseconds % GSRL_MICROROS_NANOSECONDS_PER_SECOND);
    return 0;
}
