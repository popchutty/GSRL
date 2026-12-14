/**
 ******************************************************************************
 * @file           : mid_microros_time.c
 * @brief          : 从 STM32 RTC 日历和亚秒计数生成本地时间，提供 clock_gettime 接口。
 ******************************************************************************
 */

#include "para_microros.h"
#include "rtc.h"

#include <stdint.h>
#include <time.h>

static uint32_t days_before_month(uint8_t month, uint8_t year)
{
    static const uint16_t cumulative_days[] = {
        0U, 31U, 59U, 90U, 120U, 151U,
        181U, 212U, 243U, 273U, 304U, 334U};
    if ((month < 1U) || (month > 12U)) {
        return UINT32_MAX;
    }

    uint32_t days = cumulative_days[month - 1U];
    if ((month > 2U) && ((year % 4U) == 0U)) {
        ++days;
    }
    return days;
}

int microros_clock_gettime(int clock_id, struct timespec *time_point)
{
    (void)clock_id;
    if (time_point == NULL) {
        return -1;
    }

    RTC_TimeTypeDef rtc_time = {0};
    RTC_DateTypeDef rtc_date = {0};
    if ((HAL_RTC_GetTime(&hrtc, &rtc_time, RTC_FORMAT_BIN) != HAL_OK) ||
        (HAL_RTC_GetDate(&hrtc, &rtc_date, RTC_FORMAT_BIN) != HAL_OK)) {
        return -1;
    }
    const uint32_t month_days = days_before_month(rtc_date.Month, rtc_date.Year);
    if ((month_days == UINT32_MAX) || (rtc_date.Date < 1U) ||
        (rtc_time.Hours > 23U) || (rtc_time.Minutes > 59U) ||
        (rtc_time.Seconds > 59U) ||
        (rtc_time.SubSeconds > rtc_time.SecondFraction)) {
        return -1;
    }

    // RTC 年份范围为 00 至 99，以 2000 年元旦作为本地时间起点，Unix 时间偏移由 XRCE 同步提供。
    const uint32_t days    = (365U * rtc_date.Year) +
                             ((rtc_date.Year + 3U) / 4U) +
                             month_days + (rtc_date.Date - 1U);
    const uint64_t seconds = ((uint64_t)days * 24U * 60U * 60U) +
                             ((uint64_t)rtc_time.Hours * 60U * 60U) +
                             ((uint64_t)rtc_time.Minutes * 60U) +
                             rtc_time.Seconds;
    const uint64_t elapsed_subseconds =
        (uint64_t)rtc_time.SecondFraction - rtc_time.SubSeconds;
    const uint64_t nanoseconds = rtc_time.SecondFraction == 3199U
                                     ? elapsed_subseconds * 312500ULL
                                     : (elapsed_subseconds * GSRL_MICROROS_NANOSECONDS_PER_SECOND) /
                                           ((uint64_t)rtc_time.SecondFraction + 1U);

    time_point->tv_sec  = (time_t)seconds;
    time_point->tv_nsec = (long)nanoseconds;
    return 0;
}

#if defined(__GNUC__)
__attribute__((weak))
#endif
int clock_gettime(int clock_id, struct timespec *time_point)
{
    return microros_clock_gettime(clock_id, time_point);
}
