#include "tsk_ludlc_can_test.hpp"

#include "mid_ludlc_can.hpp"
#include "tim.h"
#include "task.h"

#if !GSRL_ENABLE_LUDLC
#error "LuDLC board test requires GSRL_ENABLE_LUDLC=ON"
#endif

#if GSRL_ENABLE_MICROROS
#error "LuDLC direct board test must be built with micro-ROS disabled"
#endif

volatile uint32_t g_ludlcConnects = 0U;
volatile uint32_t g_ludlcDisconnects = 0U;
volatile uint32_t g_ludlcTxOk = 0U;
volatile uint32_t g_ludlcTxError = 0U;
volatile uint32_t g_ludlcRxOk = 0U;
volatile uint32_t g_ludlcRxRejected = 0U;
volatile uint32_t g_ludlcBeeps = 0U;
volatile uint32_t g_ludlcConnected = 0U;

namespace {
#if !GSRL_LUDLC_TEST_TX
LudlcBoardTest::CounterReceiver counterReceiver;
volatile uint32_t pendingBeeps = 0U;
#endif

void onConnect(void *)
{
    ++g_ludlcConnects;
    g_ludlcConnected = 1U;
}

void onDisconnect(void *)
{
    ++g_ludlcDisconnects;
    g_ludlcConnected = 0U;
}

void onReceive(
    uint8_t channel, const uint8_t *data, size_t size, void *)
{
#if GSRL_LUDLC_TEST_TX
    (void)channel;
    (void)data;
    (void)size;
#else
    uint32_t value = 0U;
    if (!counterReceiver.accept(channel, data, size, value)) {
        ++g_ludlcRxRejected;
        return;
    }
    (void)value;
    ++g_ludlcRxOk;
    if (pendingBeeps != UINT32_MAX) ++pendingBeeps;
#endif
}

#if GSRL_LUDLC_TEST_TX
constexpr uint32_t transmitId = LudlcBoardTest::A_TO_B_ID;
constexpr uint32_t receiveId = LudlcBoardTest::B_TO_A_ID;
#else
constexpr uint32_t transmitId = LudlcBoardTest::B_TO_A_ID;
constexpr uint32_t receiveId = LudlcBoardTest::A_TO_B_ID;
#endif

LuDLCCAN link({&hcan1, transmitId, receiveId, onReceive, nullptr, 100U,
               nullptr, nullptr, onConnect, onDisconnect, nullptr});

void receiveCANFrame(can_rx_message_t *message)
{
    if (message) (void)link.receiveFrameFromISR(*message);
}

#if !GSRL_LUDLC_TEST_TX
uint32_t configureBuzzer()
{
    uint32_t timerClock = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != 0U) timerClock *= 2U;
    const uint32_t period = timerClock / (htim4.Init.Prescaler + 1U) / 2000U;
    configASSERT(period >= 2U && period <= 65536U);
    __HAL_TIM_SET_AUTORELOAD(&htim4, period - 1U);
    __HAL_TIM_SET_COUNTER(&htim4, 0U);
    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3) != HAL_OK) Error_Handler();
    return period;
}

bool deadlineReached(TickType_t now, TickType_t deadline)
{
    return static_cast<int32_t>(now - deadline) >= 0;
}
#endif
}

extern "C" void test_task(void *argument)
{
    (void)argument;
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0U);
    CAN_Init(&hcan1, receiveCANFrame);
    while (!link.init() || !link.connect()) {
        vTaskDelay(pdMS_TO_TICKS(100U));
    }

#if GSRL_LUDLC_TEST_TX
    uint32_t counter = 0U;
    TickType_t lastSend = xTaskGetTickCount();
    for (;;) {
        (void)link.processOnce();
        g_ludlcConnected = link.isConnected() ? 1U : 0U;
        const TickType_t now = xTaskGetTickCount();
        if (link.isConnected() &&
            (now - lastSend) >= pdMS_TO_TICKS(1000U)) {
            uint8_t payload[4];
            LudlcBoardTest::encodeCounter(counter, payload);
            if (link.send(
                    LudlcBoardTest::COUNTER_CHANNEL, payload,
                    sizeof(payload))) {
                ++counter;
                ++g_ludlcTxOk;
            } else {
                ++g_ludlcTxError;
            }
            lastSend = now;
        }
        vTaskDelay(pdMS_TO_TICKS(1U));
    }
#else
    const uint32_t buzzerPeriod = configureBuzzer();
    bool buzzerOn = false;
    TickType_t transitionAt = 0U;
    for (;;) {
        (void)link.processOnce();
        g_ludlcConnected = link.isConnected() ? 1U : 0U;
        const TickType_t now = xTaskGetTickCount();
        if (buzzerOn && deadlineReached(now, transitionAt)) {
            __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0U);
            buzzerOn = false;
            transitionAt = now + pdMS_TO_TICKS(50U);
            ++g_ludlcBeeps;
        } else if (!buzzerOn && deadlineReached(now, transitionAt) &&
                   pendingBeeps != 0U) {
            --pendingBeeps;
            __HAL_TIM_SET_COMPARE(
                &htim4, TIM_CHANNEL_3, buzzerPeriod / 2U);
            buzzerOn = true;
            transitionAt = now + pdMS_TO_TICKS(100U);
        }
        vTaskDelay(pdMS_TO_TICKS(1U));
    }
#endif
}

