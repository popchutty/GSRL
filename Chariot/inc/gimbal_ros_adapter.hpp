#pragma once

#include "gimbal_command.hpp"

#include <cstdint>

// AHRS stores [w, x, y, z]; assign ROS fields by component name.
template <typename Quaternion>
inline void gsrlQuaternionToROS(const float *wxyz, Quaternion &message)
{
    message.w = wxyz[0];
    message.x = wxyz[1];
    message.y = wxyz[2];
    message.z = wxyz[3];
}

// The four InfantryContact subscriptions share one complete control snapshot.
class GimbalROSCommandAdapter
{
public:
    const GimbalCommandData &target(float pitch, float yaw, uint8_t shootCommand)
    {
        m_command.targetPitch = pitch;
        m_command.targetYaw   = yaw;
        m_command.found       = true;
        m_command.shoot       = shootCommand == 1U;
        return m_command;
    }

    const GimbalCommandData &velocity(const double linear[3],
                                      const double angular[3])
    {
        m_command.linear[0] = static_cast<float>(linear[1]);
        m_command.linear[1] = static_cast<float>(linear[0]);
        m_command.linear[2] = static_cast<float>(linear[2]);
        for (unsigned int i = 0U; i < 3U; ++i) {
            m_command.angular[i] = static_cast<float>(angular[i]);
        }
        return m_command;
    }

    void hilly(bool enabled) { m_command.hillyMode = enabled; }

    bool strategy(int8_t mode)
    {
        m_command.strategyMode = static_cast<uint8_t>(mode);
        if (++m_strategyMessageCount == 3U) {
            m_strategyMessageCount = 0U;
            return true;
        }
        return false;
    }

    const GimbalCommandData &command() const { return m_command; }

private:
    GimbalCommandData m_command{};
    unsigned int m_strategyMessageCount = 0U;
};
