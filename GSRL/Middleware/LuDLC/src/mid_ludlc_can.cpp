#include "mid_ludlc_can.hpp"

#include "mid_ludlc_can_transport.hpp"

#include "FreeRTOS.h"
#include "task.h"

extern "C" {
#include "ludlc_packet.h"
#include "ludlc_private.h"
#include "ludlc_serial_enc_impl.h"
}

#include <array>
#include <atomic>
#include <cstring>
#include <new>

struct LuDLCCAN::Impl {
    static constexpr size_t TX_SLOT_COUNT = CONFIG_LUDLC_WINDOW;
    static constexpr size_t ENCODED_CAPACITY =
        2U * (CONFIG_LUDLC_MAX_PAYLOAD_SIZE + 16U) + 2U;

    struct TxSlot {
        bool used = false;
        uint8_t channel = 0U;
        size_t size = 0U;
        std::array<uint8_t, CONFIG_LUDLC_MAX_PAYLOAD_SIZE> data{};
    };

    LuDLCCAN &owner;
    Config config;
    LuDLCCANTransport transport;
    ludlc_connection connection{};
    ludlc_sdec_state decoder{};
    std::array<uint8_t, LUDLC_MAX_PACKET_SIZE + sizeof(ludlc_csum_t)>
        receivePacket{};
    std::array<TxSlot, TX_SLOT_COUNT> txSlots{};
    std::atomic<bool> initialized{false};
    std::atomic<bool> connected{false};

    static bool writeFrame(
        void *context, uint32_t id, const uint8_t *data, size_t size,
        uint32_t timeoutMs)
    {
        auto &self = *static_cast<Impl *>(context);
        if (self.config.writeFrame) {
            return self.config.writeFrame(self.config.transportContext, id,
                                          data, size, timeoutMs);
        }
        if (!self.config.can || !data || size > 8U) return false;
        CAN_TxHeaderTypeDef header{};
        header.StdId = id;
        header.IDE = CAN_ID_STD;
        header.RTR = CAN_RTR_DATA;
        header.DLC = size;
        return CAN_Send_Data_Wait(
                   self.config.can, &header, data, timeoutMs) == HAL_OK;
    }

    explicit Impl(LuDLCCAN &ownerValue, const Config &configValue)
        : owner(ownerValue), config(configValue),
          transport({this, configValue.transmitId, configValue.receiveId,
                     writeFrame, configValue.transmitTimeoutMs})
    {
    }

    static ludlc_csum_t checksum(ludlc_csum_t current, uint8_t byte)
    {
        return ludlcCrc16Kermit(current, byte);
    }

    static ludlc_csum_t checksumToWire(ludlc_csum_t checksumValue)
    {
        return checksumValue;
    }

    static int timestamp(ludlc_timestamp_t *value)
    {
        return ludlc_default_get_timestamp(value);
    }

    static void connectedCallback(ludlc_connection *, void *context)
    {
        auto &self = *static_cast<Impl *>(context);
        self.connected.store(true);
        if (self.config.onConnect) self.config.onConnect(self.config.context);
    }

    static void disconnectedCallback(ludlc_connection *, void *context)
    {
        auto &self = *static_cast<Impl *>(context);
        self.connected.store(false);
        if (self.config.onDisconnect) {
            self.config.onDisconnect(self.config.context);
        }
    }

    static void receiveCallback(
        ludlc_connection *, ludlc_channel_t channel, const void *data,
        ludlc_payload_size_t size, ludlc_timestamp_t, void *context)
    {
        auto &self = *static_cast<Impl *>(context);
        if (self.config.onReceive) {
            self.config.onReceive(channel, static_cast<const uint8_t *>(data),
                                  size, self.config.context);
        }
    }

    static void confirmCallback(
        ludlc_connection *, int error, ludlc_channel_t channel,
        const void *data, ludlc_payload_size_t size, void *context)
    {
        auto &self = *static_cast<Impl *>(context);
        taskENTER_CRITICAL();
        for (auto &slot : self.txSlots) {
            if (slot.used && slot.data.data() == data) {
                slot.used = false;
                break;
            }
        }
        taskEXIT_CRITICAL();
        if (self.config.onConfirm) {
            self.config.onConfirm(
                error, channel, static_cast<const uint8_t *>(data), size,
                self.config.context);
        }
    }

    bool initialize()
    {
        if (initialized.load()) return true;
        static const ludlc_proto_cb protocol = {
            checksum,
            0U,
            0U,
            checksumToWire,
            timestamp,
        };
        static const ludlc_conn_cb callbacks = {
            disconnectedCallback,
            connectedCallback,
            receiveCallback,
            confirmCallback,
        };
        if (ludlc_connection_init(
                &connection, &protocol, &callbacks, this) != 0) {
            return false;
        }
        ludlc_serial_decoder_init(&decoder);
        ludlc_serial_decoder_prep(
            &connection, &decoder, receivePacket.data(), receivePacket.size());
        initialized.store(true);
        return true;
    }

    bool processReceive()
    {
        bool worked = false;
        uint8_t bytes[32];
        size_t count;
        while ((count = transport.read(bytes, sizeof(bytes))) != 0U) {
            worked = true;
            for (size_t index = 0U; index < count; ++index) {
                if (!ludlc_serial_decode(&connection, &decoder, bytes[index])) {
                    continue;
                }
                ludlc_timestamp_t receivedAt = 0U;
                (void)timestamp(&receivedAt);
                (void)ludlc_receive(
                    &connection,
                    reinterpret_cast<ludlc_packet_t *>(receivePacket.data()),
                    decoder.size, receivedAt);
                ludlc_serial_decoder_prep(
                    &connection, &decoder, receivePacket.data(),
                    receivePacket.size());
            }
        }
        return worked;
    }

    bool transmitPacket()
    {
        ludlc_senc_state encoder{};
        ludlc_serial_encoder_init(&encoder);
        const int isLast = ludlc_get_packet_to_send(
            &connection, &encoder.hdr, &encoder.hdr_size, &encoder.payload,
            &encoder.payload_size);
        if (isLast < 0) return false;
        ludlc_serial_encoder_send_eof(&encoder, isLast != 0);
        std::array<uint8_t, ENCODED_CAPACITY> encoded{};
        size_t size = 0U;
        do {
            if (size == encoded.size()) return false;
            encoded[size++] = ludlc_serial_encode(&connection, &encoder);
        } while (!ludlc_serial_encoder_idle(&encoder));
        if (!transport.write(encoded.data(), size)) {
            ludlc_handle_disconnect(&connection);
            (void)ludlc_connect(&connection);
            return false;
        }
        LUDLC_INC_STATS(&connection, tx_packet);
        (void)ludlc_platform_start_timer(
            &connection.ping_timer, CONFIG_LUDLC_PING_TIME,
            CONFIG_LUDLC_PING_TIME);
        if (isLast == 0) ludlc_platform_request_tx(&connection);
        return true;
    }

    bool process()
    {
        if (!initialized.load()) return false;
        bool worked = processReceive();
        if (ludlc_platform_take_timeout(&connection)) {
            ludlc_handle_disconnect(&connection);
            worked = true;
        }
        if (ludlc_platform_take_tx_request(&connection)) {
            worked = transmitPacket() || worked;
        }
        return worked;
    }

    bool enqueue(
        uint8_t channel, const void *data, size_t size, uint8_t ttl)
    {
        if (!connected.load() || channel == CONFIG_LUDLC_CONTROL_CHANNEL ||
            (!data && size != 0U) || size > CONFIG_LUDLC_MAX_PAYLOAD_SIZE) {
            return false;
        }
        TxSlot *selected = nullptr;
        taskENTER_CRITICAL();
        for (auto &slot : txSlots) {
            if (!slot.used) {
                slot.used = true;
                selected = &slot;
                break;
            }
        }
        taskEXIT_CRITICAL();
        if (!selected) return false;
        selected->channel = channel;
        selected->size = size;
        if (size != 0U) std::memcpy(selected->data.data(), data, size);
        if (ludlc_enqueue_data(
                &connection, channel, selected->data.data(), size, ttl) != 0) {
            taskENTER_CRITICAL();
            selected->used = false;
            taskEXIT_CRITICAL();
            return false;
        }
        return true;
    }
};

LuDLCCAN::LuDLCCAN(const Config &config) : m_config(config) {}

LuDLCCAN::~LuDLCCAN()
{
    if (!m_impl) return;
    if (m_impl->initialized.load()) {
        ludlc_connection_cleanup(&m_impl->connection);
    }
    m_impl->~Impl();
    vPortFree(m_impl);
}

bool LuDLCCAN::init()
{
    if (m_impl) return m_impl->initialize();
    if (m_config.transmitId > 0x7ffU || m_config.receiveId > 0x7ffU ||
        m_config.transmitId == m_config.receiveId ||
        m_config.transmitTimeoutMs == 0U ||
        (!m_config.writeFrame && !m_config.can)) {
        return false;
    }
    void *memory = pvPortMalloc(sizeof(Impl));
    if (!memory) return false;
    m_impl = new (memory) Impl(*this, m_config);
    if (m_impl->initialize()) return true;
    m_impl->~Impl();
    vPortFree(m_impl);
    m_impl = nullptr;
    return false;
}

bool LuDLCCAN::connect()
{
    return init() && ludlc_connect(&m_impl->connection) == 0;
}

bool LuDLCCAN::isConnected() const
{
    return m_impl && m_impl->connected.load();
}

bool LuDLCCAN::send(
    uint8_t channel, const void *data, size_t size, uint8_t ttl)
{
    return m_impl && m_impl->enqueue(channel, data, size, ttl);
}

bool LuDLCCAN::receiveFrameFromISR(const can_rx_message_t &message)
{
    CAN_Standard_Data_Frame_View frame{};
    return m_impl && CAN_Parse_Standard_Data_Frame(&message, &frame) &&
           m_impl->transport.receiveFrameFromISR(
               frame.id, frame.data, frame.length);
}

bool LuDLCCAN::receiveFrameFromISR(
    uint32_t id, const uint8_t *data, size_t size)
{
    return m_impl && m_impl->transport.receiveFrameFromISR(id, data, size);
}

bool LuDLCCAN::processOnce()
{
    return m_impl && m_impl->process();
}

void LuDLCCAN::run()
{
    if (!init()) return;
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10U));
        (void)m_impl->process();
    }
}
