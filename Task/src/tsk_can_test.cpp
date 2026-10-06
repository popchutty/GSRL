#include "tsk_can_test.hpp"
#include "drv_can.h"
#include "tim.h"
#include "task.h"

#if GSRL_ENABLE_MICROROS
#error "CAN board test must be built with micro-ROS disabled"
#endif

// Debugger-visible counters. txOk means hardware transmission completed.
volatile uint32_t g_canTestTxOk = 0;
volatile uint32_t g_canTestTxError = 0;
volatile uint32_t g_canTestRxOk = 0;
volatile uint32_t g_canTestRxRejected = 0;
volatile uint32_t g_canTestBeeps = 0;

namespace {
#if !GSRL_CAN_TEST_TX
volatile uint32_t pendingBeeps = 0;

void receiveFrame(can_rx_message_t *message)
{
    CAN_Standard_Data_Frame_View frame{};
    if (!CAN_Parse_Standard_Data_Frame(message, &frame) ||
        !CanBoardTest::matches(frame.id, frame.data, frame.length)) {
        ++g_canTestRxRejected;
        return;
    }
    ++g_canTestRxOk;
    // ISR only records the event; PWM and delays belong to the task.
    if (pendingBeeps != UINT32_MAX) {
        ++pendingBeeps;
    }
}
#endif
}

extern "C" void test_task(void *argument)
{
    (void)argument;
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0U);
#if GSRL_CAN_TEST_TX
    CAN_Init(&hcan1, nullptr);
    CAN_TxHeaderTypeDef header{};
    header.StdId = CanBoardTest::FRAME_ID;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = sizeof(CanBoardTest::PAYLOAD);
    TickType_t lastWake = xTaskGetTickCount();
    for (;;) {
        if (CAN_Send_Data_Wait(&hcan1, &header, CanBoardTest::PAYLOAD, 100U) == HAL_OK) {
            ++g_canTestTxOk;
        } else {
            ++g_canTestTxError;
        }
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(1000U));
    }
#else
    // TIM4 is on APB1; its clock doubles when the APB prescaler is not 1.
    uint32_t timerClock = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != 0U) {
        timerClock *= 2U;
    }
    const uint32_t period = timerClock / (htim4.Init.Prescaler + 1U) / 2000U;
    configASSERT(period >= 2U && period <= 65536U);
    __HAL_TIM_SET_AUTORELOAD(&htim4, period - 1U);
    __HAL_TIM_SET_COUNTER(&htim4, 0U);
    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3) != HAL_OK) {
        Error_Handler();
    }
    CAN_Init(&hcan1, receiveFrame);
    for (;;) {
        taskENTER_CRITICAL();
        const bool received = pendingBeeps != 0U;
        if (received) {
            --pendingBeeps;
        }
        taskEXIT_CRITICAL();
        if (received) {
            __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, period / 2U);
            vTaskDelay(pdMS_TO_TICKS(100U));
            __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0U);
            ++g_canTestBeeps;
            vTaskDelay(pdMS_TO_TICKS(50U));
        } else {
            vTaskDelay(pdMS_TO_TICKS(1U));
        }
    }
#endif
}
