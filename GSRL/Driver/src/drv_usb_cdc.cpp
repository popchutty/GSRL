/**
 ******************************************************************************
 * @file           : drv_usb_cdc.cpp
 * @brief          : USB CDC 字节流适配器实现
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

extern "C" USBD_HandleTypeDef hUsbDeviceFS;

/* Variables -----------------------------------------------------------------*/
namespace
{
    USBCDCByteStream *s_activeStream = nullptr;
    USBD_CDC_ItfTypeDef originalCallbacks;

    int8_t receivePacket(uint8_t *buffer, uint32_t *length)
    {
        if (s_activeStream != nullptr) {
            s_activeStream->receiveFromISR(buffer, *length);
        }
        return originalCallbacks.Receive(buffer, length);
    }

    int8_t completePacket(uint8_t *buffer, uint32_t *length, uint8_t endpoint)
    {
        const int8_t status = originalCallbacks.TransmitCplt(buffer, length, endpoint);
        if (s_activeStream != nullptr) {
            s_activeStream->transmitCompleteFromISR();
        }
        return status;
    }
}

/* Exported functions --------------------------------------------------------*/
USBCDCByteStream::USBCDCByteStream()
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

USBCDCByteStream::USBCDCByteStream(const Config &config)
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

bool USBCDCByteStream::defaultTransmit(
    const uint8_t *buffer,
    size_t length,
    void *context)
{
    (void)context;
    if ((buffer == nullptr) || (length == 0U) || (length > UINT16_MAX)) {
        return false;
    }
    // 枚举完成前或断开后，CDC 类数据可能为空。
    taskENTER_CRITICAL();
    const bool sent = hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED &&
                      hUsbDeviceFS.pClassData != nullptr &&
                      CDC_Transmit_FS(const_cast<uint8_t *>(buffer), static_cast<uint16_t>(length)) == USBD_OK;
    taskEXIT_CRITICAL();
    return sent;
}

uint32_t USBCDCByteStream::defaultMillis(void *context)
{
    (void)context;
    return HAL_GetTick();
}

void USBCDCByteStream::defaultDelay(uint32_t milliseconds, void *context)
{
    (void)context;
    vTaskDelay(pdMS_TO_TICKS(milliseconds));
}

bool USBCDCByteStream::init()
{
    if (m_useDefaultBSP) {
        m_txSemaphore = xSemaphoreCreateBinaryStatic(&m_txSemaphoreStorage);
        configASSERT(m_txSemaphore != nullptr);
        m_config.transmit       = defaultTransmit;
        m_config.millis         = defaultMillis;
        m_config.delay          = defaultDelay;
        m_config.context        = nullptr;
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
    m_initialized  = true;
    m_lastStatus   = STATUS_OK;
    s_activeStream = this;
    if (m_useDefaultBSP) {
        // 在启动 USB 前接入通知，保留生成代码对端点的处理。
        if (USBD_Interface_fops_FS.Receive != receivePacket) {
            originalCallbacks                   = USBD_Interface_fops_FS;
            USBD_Interface_fops_FS.Receive      = receivePacket;
            USBD_Interface_fops_FS.TransmitCplt = completePacket;
            MX_USB_DEVICE_Init();
        }
    }
    return true;
}

bool USBCDCByteStream::open()
{
    if (!m_initialized) {
        m_lastStatus = STATUS_NOT_INITIALIZED;
        return false;
    }
    reset();
    s_activeStream = this;
    m_lastStatus   = STATUS_OK;
    return true;
}

bool USBCDCByteStream::close()
{
    if (!m_initialized) {
        return true;
    }
    if (s_activeStream == this) {
        s_activeStream = nullptr;
    }
    reset();
    return true;
}

void USBCDCByteStream::reset()
{
    taskENTER_CRITICAL();
    m_rxHead     = 0U;
    m_rxTail     = 0U;
    m_rxOverflow = false;
    m_txComplete = false;
    taskEXIT_CRITICAL();
}

void USBCDCByteStream::setStatus(Status status, bool &error)
{
    m_lastStatus = status;
    error        = (status != STATUS_OK) && (status != STATUS_TIMEOUT);
}

size_t USBCDCByteStream::write(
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

    ++m_statistics.writes;
    const uint32_t start = m_config.millis(m_config.context);
    if (m_useDefaultBSP) {
        (void)xSemaphoreTake(m_txSemaphore, 0U);
    }
    m_txComplete = false;
    if (!m_config.transmit(buffer, length, m_config.context)) {
        ++m_statistics.failures;
        setStatus(STATUS_IO_ERROR, error);
        return 0U;
    }

    if (m_useDefaultBSP) {
        // 发送完成中断直接唤醒任务。提前到达的完成信号会保留，无需逐段轮询。
        const bool completed = xSemaphoreTake(m_txSemaphore,
                                              pdMS_TO_TICKS(m_config.writeTimeoutMs)) == pdTRUE;
        m_statistics.waitMs += m_config.millis(m_config.context) - start;
        if (!completed) {
            ++m_statistics.failures;
            setStatus(STATUS_TIMEOUT, error);
            return 0U;
        }
    } else {
        while (!m_txComplete) {
            if ((m_config.millis(m_config.context) - start) >=
                m_config.writeTimeoutMs) {
                m_statistics.waitMs += m_config.millis(m_config.context) - start;
                ++m_statistics.failures;
                setStatus(STATUS_TIMEOUT, error);
                return 0U;
            }
            m_config.delay(1U, m_config.context);
        }
    }
    if (!m_useDefaultBSP) {
        m_statistics.waitMs += m_config.millis(m_config.context) - start;
    }
    m_statistics.bytes += static_cast<uint32_t>(length);
    std::atomic_thread_fence(std::memory_order_acquire);
    setStatus(STATUS_OK, error);
    return length;
}

size_t USBCDCByteStream::read(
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
            m_rxHead     = m_rxTail;
            m_rxOverflow = false;
            taskEXIT_CRITICAL();
            setStatus(STATUS_OVERFLOW, error);
            return 0U;
        }

        size_t count = 0U;
        while ((m_rxHead != m_rxTail) && (count < length)) {
            std::atomic_thread_fence(std::memory_order_acquire);
            buffer[count++] = m_rxBuffer[m_rxHead];
            m_rxHead        = (m_rxHead + 1U) % RX_BUFFER_SIZE;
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

size_t USBCDCByteStream::receiveFromISR(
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

void USBCDCByteStream::transmitCompleteFromISR()
{
    if (m_initialized) {
        std::atomic_thread_fence(std::memory_order_release);
        m_txComplete = true;
        if (m_useDefaultBSP) {
            BaseType_t woken = pdFALSE;
            (void)xSemaphoreGiveFromISR(m_txSemaphore, &woken);
            portYIELD_FROM_ISR(woken);
        }
    }
}

USBCDCByteStream::Status USBCDCByteStream::getLastStatus() const
{
    return m_lastStatus;
}
