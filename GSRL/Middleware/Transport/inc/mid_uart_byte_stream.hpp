/**
 ******************************************************************************
 * @file           : mid_uart_byte_stream.hpp
 * @brief          : 声明使用普通模式 DMA 的 UART 字节流适配器及其专用缓冲区。
 ******************************************************************************
 */

#pragma once

#include "drv_uart.h"
#include "mid_buffered_byte_stream.hpp"
#include "semphr.h"

/** 串口独占普通模式 DMA，收发缓冲区位于普通 SRAM。字节流接口由同一任务调用，中断负责通知收发完成。 */
class UARTByteStream final : public ByteStream
{
public:
    static constexpr uint16_t DMA_BUFFER_SIZE = 1024U;
    explicit UARTByteStream(UART_HandleTypeDef &uart);
    bool init() override;
    bool open() override;
    bool close() override;
    size_t write(const uint8_t *buffer, size_t length, bool &error) override;
    size_t read(uint8_t *buffer, size_t length, uint32_t timeoutMs, bool &error) override;

private:
    void receiveFromISR(uint16_t position, bool completed);
    void transmitCompleteFromISR();
    void errorFromISR();

    static size_t transmit(void *context, const uint8_t *buffer, size_t length, bool &error);
    UART_HandleTypeDef &m_uart;
    BufferedByteStream m_stream;
    StaticSemaphore_t m_txStorage{};
    SemaphoreHandle_t m_txComplete = nullptr;
    uint8_t m_rxDMA[DMA_BUFFER_SIZE]{};
    uint8_t m_txDMA[DMA_BUFFER_SIZE]{};
    uint16_t m_rxPosition = 0U;
    std::atomic<bool> m_open{false};
    std::atomic<bool> m_fault{false};
    std::atomic<bool> m_txSucceeded{false};
};
