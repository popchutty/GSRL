#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef uint32_t TickType_t;

#define pdTRUE 1
#define pdFALSE 0
#define pdPASS pdTRUE
#define portMAX_DELAY UINT32_MAX
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define configTICK_RATE_HZ 1000U

typedef struct FakeSemaphore {
    unsigned int taken;
} StaticSemaphore_t;
typedef StaticSemaphore_t *SemaphoreHandle_t;

struct FakeTimer;
typedef struct FakeTimer *TimerHandle_t;
typedef void (*TimerCallbackFunction_t)(TimerHandle_t);
typedef struct FakeTimer {
    void *id;
    TimerCallbackFunction_t callback;
    TickType_t period;
    BaseType_t reload;
    unsigned int active;
} StaticTimer_t;

typedef void *TaskHandle_t;

extern unsigned int fake_task_notification_count;
extern unsigned int fake_timer_start_count;
extern unsigned int fake_timer_stop_count;
extern unsigned int fake_timer_delete_count;
extern unsigned int fake_mutex_create_count;

static inline void *pvPortMalloc(size_t size)
{
    return calloc(1U, size);
}

static inline void vPortFree(void *pointer)
{
    free(pointer);
}

static inline void fake_task_enter_critical(void) {}
static inline void fake_task_exit_critical(void) {}

#define taskENTER_CRITICAL() fake_task_enter_critical()
#define taskEXIT_CRITICAL() fake_task_exit_critical()

