/**
 ******************************************************************************
 * @file           : mid_uart_byte_stream.cpp
 * @brief          : 对接 UART DMA 收发与中断通知，管理超时及端口释放。
 ******************************************************************************
 */

#include "mid_uart_byte_stream.hpp"

#include <cstring>

namespace
{
    constexpr uint32_t WRITE_TIMEOUT_MS = 100U;
}

UARTByteStream::UARTByteStream(UART_HandleTypeDef &uart)
    : m_uart(uart), m_stream({this, transmit, nullptr, nullptr, nullptr})
{
}

bool UARTByteStream::init()
{
    if (!UART_HasNormalDMA(&m_uart)) {
        return false;
    }
    if (!m_txComplete) {
        m_txComplete = xSemaphoreCreateBinaryStatic(&m_txStorage);
    }
    return m_txComplete && m_stream.init();
}

bool UARTByteStream::open()
{
    if (m_open.load() && !m_fault.load()) {
        return true;
    }
    if (!close() || !init()) {
        return false;
    }
    static const UART_EventCallbacks_t events = {
        [](void *context, uint16_t position, bool completed) {
            static_cast<UARTByteStream *>(context)->receiveFromISR(position, completed);
        },
        [](void *context) { static_cast<UARTByteStream *>(context)->transmitCompleteFromISR(); },
        [](void *context) { static_cast<UARTByteStream *>(context)->errorFromISR(); },
    };
    if (!UART_RegisterEvents(&m_uart, &events, this)) {
        return false;
    }
    m_rxPosition  = 0U;
    m_fault       = false;
    m_txSucceeded = false;
    while (xSemaphoreTake(m_txComplete, 0U) == pdTRUE) {}
    if (!m_stream.open()) {
        UART_UnregisterEvents(&m_uart, this);
        return false;
    }
    m_open = true;
    if (UART_ReceiveDMA(&m_uart, this, m_rxDMA, DMA_BUFFER_SIZE) != HAL_OK) {
        (void)close();
        return false;
    }
    // 连续接收时可能一直没有空闲中断，因此保留半满和全满回调。
    return true;
}

bool UARTByteStream::close()
{
    if (m_open.load()) {
        // 停止期间禁止接收回调重新启动 DMA。
        m_fault = true;
        if (UART_AbortDMA(&m_uart, this) != HAL_OK) {
            return false;
        }
        UART_UnregisterEvents(&m_uart, this);
    }
    m_open = false;
    return m_stream.close();
}

void UARTByteStream::receiveFromISR(uint16_t position, bool completed)
{
    if (!m_open.load() || m_fault.load()) {
        return;
    }
    if (position > DMA_BUFFER_SIZE) {
        errorFromISR();
        return;
    }
    if (position < m_rxPosition) {
        errorFromISR();
        return;
    }
    const size_t length = position - m_rxPosition;
    if (m_stream.receiveFromISR(m_rxDMA + m_rxPosition, length) != length) {
        errorFromISR();
        return;
    }
    m_rxPosition = position;
    if (completed) {
        m_rxPosition = 0U;
        if (UART_ReceiveDMA(&m_uart, this, m_rxDMA, DMA_BUFFER_SIZE) != HAL_OK) {
            errorFromISR();
        }
    }
}

void UARTByteStream::transmitCompleteFromISR()
{
    m_txSucceeded    = true;
    BaseType_t woken = pdFALSE;
    (void)xSemaphoreGiveFromISR(m_txComplete, &woken);
    portYIELD_FROM_ISR(woken);
}

void UARTByteStream::errorFromISR()
{
    m_fault       = true;
    m_txSucceeded = false;
    m_stream.setErrorFromISR();
    BaseType_t woken = pdFALSE;
    (void)xSemaphoreGiveFromISR(m_txComplete, &woken);
    portYIELD_FROM_ISR(woken);
}

size_t UARTByteStream::transmit(void *context, const uint8_t *buffer, size_t length, bool &error)
{
    auto &self = *static_cast<UARTByteStream *>(context);
    error      = self.m_fault.load() || length > DMA_BUFFER_SIZE;
    if (error) {
        return 0U;
    }
    while (xSemaphoreTake(self.m_txComplete, 0U) == pdTRUE) {}
    self.m_txSucceeded = false;
    // DMA 无法访问 CCM RAM，调用方的序列化数据需要先复制到发送缓冲区。
    std::memcpy(self.m_txDMA, buffer, length);
    if (UART_TransmitDMA(&self.m_uart, &self, self.m_txDMA, static_cast<uint16_t>(length)) != HAL_OK) {
        error = true;
        return 0U;
    }
    if (xSemaphoreTake(self.m_txComplete, pdMS_TO_TICKS(WRITE_TIMEOUT_MS)) != pdTRUE ||
        !self.m_txSucceeded.load() || self.m_fault.load()) {
        // 同步终止 DMA 后才能复用发送缓冲区。
        if (UART_AbortTransmitDMA(&self.m_uart, &self) != HAL_OK) {
            self.m_fault = true; // 全量中止成功并重新打开之前，不得复用 DMA 缓冲区。
        }
        error = true;
        return 0U;
    }
    return length;
}

size_t UARTByteStream::write(const uint8_t *buffer, size_t length, bool &error)
{
    return m_stream.write(buffer, length, error);
}

size_t UARTByteStream::read(uint8_t *buffer, size_t length, uint32_t timeoutMs, bool &error)
{
    const size_t count = m_stream.read(buffer, length, timeoutMs, error);
    if (error) {
        m_fault = true;
    }
    return count;
}
