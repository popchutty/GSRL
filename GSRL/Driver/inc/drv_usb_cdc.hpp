/**
 ******************************************************************************
 * @file           : drv_usb_cdc.hpp
 * @brief          : USB CDC 字节流适配器
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */

/* Define to prevent recursive inclusion -------------------------------------*/
#pragma once

/* Includes ------------------------------------------------------------------*/
#include "mid_byte_stream.hpp"
#include "FreeRTOS.h"
#include "semphr.h"

#include <cstddef>
#include <cstdint>

/* Exported types ------------------------------------------------------------*/
class USBCDCByteStream final : public ByteStream
{
public:
    enum Status : uint8_t {
        STATUS_OK,
        STATUS_TIMEOUT,
        STATUS_OVERFLOW,
        STATUS_IO_ERROR,
        STATUS_INVALID_ARGUMENT,
        STATUS_NOT_INITIALIZED,
    };

    struct Config {
        bool (*transmit)(
            const uint8_t *buffer,
            size_t length,
            void *context)                                  = nullptr;
        uint32_t (*millis)(void *context)                   = nullptr;
        void (*delay)(uint32_t milliseconds, void *context) = nullptr;
        void *context                                       = nullptr;
        uint32_t writeTimeoutMs                             = 100U;
    };

    /** 使用当前工程 CubeMX USB CDC 和 FreeRTOS 默认实现。 */
    USBCDCByteStream();

    /** 使用自定义 USB BSP 操作。 */
    explicit USBCDCByteStream(const Config &config);

    bool init() override;
    bool open() override;
    bool close() override;
    size_t write(
        const uint8_t *buffer,
        size_t length,
        bool &error) override;
    size_t read(
        uint8_t *buffer,
        size_t length,
        uint32_t timeoutMs,
        bool &error) override;

    size_t receiveFromISR(const uint8_t *buffer, size_t length);
    void transmitCompleteFromISR();
    Status getLastStatus() const;
    struct Statistics {
        uint32_t writes;
        uint32_t bytes;
        uint32_t waitMs;
        uint32_t failures;
    };
    const volatile Statistics &statistics() const { return m_statistics; }

private:
    static constexpr size_t RX_BUFFER_SIZE             = 2048U;
    static constexpr uint32_t DEFAULT_WRITE_TIMEOUT_MS = 100U;

    static bool defaultTransmit(
        const uint8_t *buffer,
        size_t length,
        void *context);
    static uint32_t defaultMillis(void *context);
    static void defaultDelay(uint32_t milliseconds, void *context);
    void reset();
    void setStatus(Status status, bool &error);

    Config m_config;
    uint8_t m_rxBuffer[RX_BUFFER_SIZE];
    volatile size_t m_rxHead;
    volatile size_t m_rxTail;
    volatile bool m_rxOverflow;
    volatile bool m_txComplete;
    Status m_lastStatus;
    bool m_useDefaultBSP;
    bool m_initialized;
    StaticSemaphore_t m_txSemaphoreStorage{};
    SemaphoreHandle_t m_txSemaphore = nullptr;
    volatile Statistics m_statistics{};
};
