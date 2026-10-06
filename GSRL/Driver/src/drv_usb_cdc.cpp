/**
 ******************************************************************************
 * @file           : drv_usb_cdc.cpp
 * @brief          : USB CDC byte stream driver implementation
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "drv_usb_cdc.hpp"

#include "FreeRTOS.h"
#include "main.h"
#include "task.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"

#include <atomic>
#include <climits>

/* Exported functions --------------------------------------------------------*/
USBCDCDriver::USBCDCDriver()
    : m_config{},
      m_rxBuffer{},
      m_rxHead(0U),
      m_rxTail(0U),
      m_rxOverflow(false),
      m_txComplete(false),
      m_lastStatus(STATUS_NOT_INITIALIZED),
      m_useDefaultBSP(true),
      m_initialized(false)
{
}

USBCDCDriver::USBCDCDriver(const Config &config)
    : m_config(config),
      m_rxBuffer{},
      m_rxHead(0U),
      m_rxTail(0U),
      m_rxOverflow(false),
      m_txComplete(false),
      m_lastStatus(STATUS_NOT_INITIALIZED),
      m_useDefaultBSP(false),
      m_initialized(false)
{
}

bool USBCDCDriver::defaultTransmit(
    const uint8_t *buffer,
    size_t length,
    void *context)
{
    (void)context;
    if ((buffer == nullptr) || (length == 0U) || (length > UINT16_MAX)) {
        return false;
    }
    return CDC_Transmit_FS(
               const_cast<uint8_t *>(buffer), static_cast<uint16_t>(length)) ==
           USBD_OK;
}

uint32_t USBCDCDriver::defaultMillis(void *context)
{
    (void)context;
    return HAL_GetTick();
}

void USBCDCDriver::defaultDelay(uint32_t milliseconds, void *context)
{
    (void)context;
    vTaskDelay(pdMS_TO_TICKS(milliseconds));
}

bool USBCDCDriver::init()
{
    if (m_useDefaultBSP) {
        m_config.transmit = defaultTransmit;
        m_config.millis = defaultMillis;
        m_config.delay = defaultDelay;
        m_config.context = nullptr;
        m_config.writeTimeoutMs = DEFAULT_WRITE_TIMEOUT_MS;
    }
    if ((m_config.transmit == nullptr) || (m_config.millis == nullptr) ||
        (m_config.delay == nullptr)) {
        m_lastStatus = STATUS_INVALID_ARGUMENT;
        return false;
    }
    if (m_config.writeTimeoutMs == 0U) {
        m_config.writeTimeoutMs = DEFAULT_WRITE_TIMEOUT_MS;
    }

    reset();
    m_initialized = true;
    m_lastStatus = STATUS_OK;
    if (m_useDefaultBSP) {
        MX_USB_DEVICE_Init();
    }
    return true;
}

bool USBCDCDriver::open()
{
    if (!m_initialized) {
        m_lastStatus = STATUS_NOT_INITIALIZED;
        return false;
    }
    reset();
    m_lastStatus = STATUS_OK;
    return true;
}

bool USBCDCDriver::close()
{
    if (!m_initialized) {
        return true;
    }
    reset();
    return true;
}

void USBCDCDriver::reset()
{
    taskENTER_CRITICAL();
    m_rxHead = 0U;
    m_rxTail = 0U;
    m_rxOverflow = false;
    m_txComplete = false;
    taskEXIT_CRITICAL();
}

void USBCDCDriver::setStatus(Status status, bool &error)
{
    m_lastStatus = status;
    error = (status != STATUS_OK) && (status != STATUS_TIMEOUT);
}

size_t USBCDCDriver::write(
    const uint8_t *buffer,
    size_t length,
    bool &error)
{
    if (!m_initialized) {
        setStatus(STATUS_NOT_INITIALIZED, error);
        return 0U;
    }
    if ((buffer == nullptr) || (length == 0U)) {
        setStatus(STATUS_INVALID_ARGUMENT, error);
        return 0U;
    }

    m_txComplete = false;
    if (!m_config.transmit(buffer, length, m_config.context)) {
        setStatus(STATUS_IO_ERROR, error);
        return 0U;
    }

    const uint32_t start = m_config.millis(m_config.context);
    while (!m_txComplete) {
        if ((m_config.millis(m_config.context) - start) >=
            m_config.writeTimeoutMs) {
            setStatus(STATUS_TIMEOUT, error);
            return 0U;
        }
        m_config.delay(1U, m_config.context);
    }
    std::atomic_thread_fence(std::memory_order_acquire);
    setStatus(STATUS_OK, error);
    return length;
}

size_t USBCDCDriver::read(
    uint8_t *buffer,
    size_t length,
    uint32_t timeoutMs,
    bool &error)
{
    if (!m_initialized) {
        setStatus(STATUS_NOT_INITIALIZED, error);
        return 0U;
    }
    if ((buffer == nullptr) || (length == 0U)) {
        setStatus(STATUS_INVALID_ARGUMENT, error);
        return 0U;
    }

    const uint32_t start = m_config.millis(m_config.context);
    do {
        if (m_rxOverflow) {
            taskENTER_CRITICAL();
            m_rxHead = m_rxTail;
            m_rxOverflow = false;
            taskEXIT_CRITICAL();
            setStatus(STATUS_OVERFLOW, error);
            return 0U;
        }

        size_t count = 0U;
        while ((m_rxHead != m_rxTail) && (count < length)) {
            std::atomic_thread_fence(std::memory_order_acquire);
            buffer[count++] = m_rxBuffer[m_rxHead];
            m_rxHead = (m_rxHead + 1U) % RX_BUFFER_SIZE;
        }
        if (count != 0U) {
            setStatus(STATUS_OK, error);
            return count;
        }
        if (timeoutMs == 0U) {
            break;
        }
        m_config.delay(1U, m_config.context);
    } while ((m_config.millis(m_config.context) - start) < timeoutMs);

    setStatus(STATUS_TIMEOUT, error);
    return 0U;
}

size_t USBCDCDriver::receiveFromISR(
    const uint8_t *buffer,
    size_t length)
{
    if (!m_initialized || (buffer == nullptr)) {
        return 0U;
    }

    size_t accepted = 0U;
    while (accepted < length) {
        const size_t nextTail = (m_rxTail + 1U) % RX_BUFFER_SIZE;
        if (nextTail == m_rxHead) {
            m_rxOverflow = true;
            break;
        }
        m_rxBuffer[m_rxTail] = buffer[accepted++];
        std::atomic_thread_fence(std::memory_order_release);
        m_rxTail = nextTail;
    }
    return accepted;
}

void USBCDCDriver::transmitCompleteFromISR()
{
    if (m_initialized) {
        std::atomic_thread_fence(std::memory_order_release);
        m_txComplete = true;
    }
}

USBCDCDriver::Status USBCDCDriver::getLastStatus() const
{
    return m_lastStatus;
}
