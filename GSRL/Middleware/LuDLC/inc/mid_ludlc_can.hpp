#pragma once

#include "drv_can.h"
extern "C" {
#include "ludlc.h"
}

#include <cstddef>
#include <cstdint>

class LuDLCCAN
{
public:
    using ReceiveCallback = void (*)(uint8_t channel, const uint8_t *data,
                                     size_t size, void *context);
    using ConnectionCallback = void (*)(void *context);
    using ConfirmCallback = void (*)(int error, uint8_t channel,
                                     const uint8_t *data, size_t size,
                                     void *context);
    using FrameWriter = bool (*)(void *context, uint32_t id,
                                 const uint8_t *data, size_t size,
                                 uint32_t timeoutMs);

    struct Config {
        CAN_HandleTypeDef *can = nullptr;
        uint16_t transmitId = 0U;
        uint16_t receiveId = 0U;
        ReceiveCallback onReceive = nullptr;
        void *context = nullptr;
        uint32_t transmitTimeoutMs = 100U;
        FrameWriter writeFrame = nullptr;
        void *transportContext = nullptr;
        ConnectionCallback onConnect = nullptr;
        ConnectionCallback onDisconnect = nullptr;
        ConfirmCallback onConfirm = nullptr;
    };

    explicit LuDLCCAN(const Config &config);
    ~LuDLCCAN();
    LuDLCCAN(const LuDLCCAN &) = delete;
    LuDLCCAN &operator=(const LuDLCCAN &) = delete;

    bool init();
    bool connect();
    bool isConnected() const;
    bool send(uint8_t channel, const void *data, size_t size,
              uint8_t ttl = LUDLC_DEFAULT_TTL);
    bool receiveFrameFromISR(const can_rx_message_t &message);
    bool receiveFrameFromISR(
        uint32_t id, const uint8_t *data, size_t size);
    bool processOnce();
    void run();

private:
    struct Impl;
    Impl *m_impl = nullptr;
    Config m_config;
};
