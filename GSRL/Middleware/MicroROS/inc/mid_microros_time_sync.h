/**
 ******************************************************************************
 * @file           : mid_microros_time_sync.h
 * @brief          : 声明会话异步校时的启动、轮询、状态重置及时间间隔换算接口。
 ******************************************************************************
 */

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 在工作任务创建或销毁会话时调用。
void microros_time_sync_reset(void);
int64_t microros_duration_to_epoch_nanos(int64_t localDuration);

typedef enum {
    GSRL_TIME_SYNC_IDLE,
    GSRL_TIME_SYNC_PENDING,
    GSRL_TIME_SYNC_SUCCEEDED,
    GSRL_TIME_SYNC_FAILED
} GSRLMicroROSTimeSyncStatus;

// 与发布共用工作任务和会话。启动时只发送，轮询时只推进一段拟合，不等待响应。
int microros_time_sync_start(int timeoutMs);
int microros_time_sync_pending(void);
// 若本轮执行器已轮询会话，将 receive 设为零。
GSRLMicroROSTimeSyncStatus microros_time_sync_poll(int receive);

#ifdef __cplusplus
}
#endif
