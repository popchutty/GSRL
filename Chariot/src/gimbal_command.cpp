#include "gimbal_command.hpp"

#include <cmath>

namespace {
bool validAxis(float value)
{
    return std::isfinite(value);
}
}

bool GimbalCommandState::accept(const GimbalCommandData &command, uint32_t tick)
{
    if (!std::isfinite(command.targetPitch) ||
        !std::isfinite(command.targetYaw)) {
        return false;
    }
    for (unsigned int i = 0U; i < 3U; ++i) {
        if (!validAxis(command.linear[i]) ||
            !validAxis(command.angular[i])) {
            return false;
        }
    }
    taskENTER_CRITICAL();
    m_pending = command;
    m_pendingTick = tick;
    m_hasCommand = true;
    taskEXIT_CRITICAL();
    return true;
}

bool GimbalCommandState::isFreshAt(uint32_t tick) const
{
    taskENTER_CRITICAL();
    const bool fresh = m_hasCommand &&
                       static_cast<uint32_t>(tick - m_pendingTick) <= COMMAND_TIMEOUT_MS;
    taskEXIT_CRITICAL();
    return fresh;
}

void GimbalCommandState::refresh(uint32_t tick)
{
    GimbalCommandData latest{};
    uint32_t lastTick = 0U;
    bool hasCommand = false;
    taskENTER_CRITICAL();
    latest = m_pending;
    lastTick = m_pendingTick;
    hasCommand = m_hasCommand;
    taskEXIT_CRITICAL();

    m_fresh = hasCommand &&
              static_cast<uint32_t>(tick - lastTick) <= COMMAND_TIMEOUT_MS;
    m_active = latest;
    if (!m_fresh) {
        m_active.hillyMode = false;
        m_active.found = false;
        m_active.shoot = false;
        m_active.strategyMode = 0U;
        for (unsigned int i = 0U; i < 3U; ++i) {
            m_active.linear[i] = 0.0f;
            m_active.angular[i] = 0.0f;
        }
    }
}
