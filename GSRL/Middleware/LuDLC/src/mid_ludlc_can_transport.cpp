#include "mid_ludlc_can_transport.hpp"

uint16_t ludlcCrc16Kermit(uint16_t checksum, uint8_t byte)
{
    checksum ^= byte;
    for (uint8_t bit = 0U; bit < 8U; ++bit) {
        checksum = (checksum & 1U) != 0U
                       ? static_cast<uint16_t>((checksum >> 1U) ^ 0x8408U)
                       : static_cast<uint16_t>(checksum >> 1U);
    }
    return checksum;
}

bool LuDLCCANTransport::write(const uint8_t *data, size_t size)
{
    if ((!data && size != 0U) || !m_config.writeFrame ||
        m_config.writeTimeoutMs == 0U) {
        ++m_txErrors;
        return false;
    }
    size_t sent = 0U;
    while (sent < size) {
        const size_t frameSize =
            size - sent < MAX_FRAME_PAYLOAD ? size - sent : MAX_FRAME_PAYLOAD;
        if (!m_config.writeFrame(m_config.context, m_config.transmitId,
                                 data + sent, frameSize,
                                 m_config.writeTimeoutMs)) {
            ++m_txErrors;
            return false;
        }
        ++m_txFrames;
        sent += frameSize;
    }
    return true;
}

bool LuDLCCANTransport::pushFromISR(uint8_t byte)
{
    const size_t tail = m_tail.load(std::memory_order_relaxed);
    const size_t next = (tail + 1U) % sizeof(m_rx);
    if (next == m_head.load(std::memory_order_acquire)) return false;
    m_rx[tail] = byte;
    m_tail.store(next, std::memory_order_release);
    return true;
}

void LuDLCCANTransport::resynchronizeFromISR()
{
    m_head.store(0U, std::memory_order_release);
    m_tail.store(0U, std::memory_order_release);
    m_desynchronized.store(false, std::memory_order_release);
}

bool LuDLCCANTransport::receiveFrameFromISR(
    FrameId id, const uint8_t *data, size_t size)
{
    if (id != m_config.receiveId) return false;
    if ((!data && size != 0U) || size > MAX_FRAME_PAYLOAD) {
        ++m_rxRejected;
        return false;
    }
    ++m_rxFrames;
    for (size_t index = 0U; index < size; ++index) {
        const uint8_t byte = data[index];
        if (m_desynchronized.load(std::memory_order_acquire)) {
            if (byte != SOF) continue;
            resynchronizeFromISR();
        }
        if (!pushFromISR(byte)) {
            if (!m_desynchronized.exchange(true, std::memory_order_acq_rel)) {
                ++m_rxOverflow;
            }
        }
    }
    return true;
}

size_t LuDLCCANTransport::read(uint8_t *data, size_t capacity)
{
    if (!data && capacity != 0U) return 0U;
    size_t count = 0U;
    size_t head = m_head.load(std::memory_order_relaxed);
    while (count < capacity &&
           head != m_tail.load(std::memory_order_acquire)) {
        data[count++] = m_rx[head];
        head = (head + 1U) % sizeof(m_rx);
        m_head.store(head, std::memory_order_release);
    }
    return count;
}

LuDLCCANTransport::Stats LuDLCCANTransport::stats() const
{
    return {m_rxFrames.load(), m_rxRejected.load(), m_rxOverflow.load(),
            m_txFrames.load(), m_txErrors.load()};
}
