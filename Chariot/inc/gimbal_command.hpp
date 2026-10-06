#pragma once

#include "FreeRTOS.h"
#include "task.h"

#include <cstdint>

struct GimbalCommandData {
    float targetPitch = 0.0f;
    float targetYaw = 0.0f;
    float linear[3]{};
    float angular[3]{};
    bool hillyMode = false;
    bool found = false;
    bool shoot = false;
    uint8_t strategyMode = 0;
};

// The ROS task writes one complete command; the 1 ms control task takes a
// bounded snapshot. No ROS or USB operation runs in the motor control loop.
class GimbalCommandState {
public:
    static constexpr uint32_t COMMAND_TIMEOUT_MS = 200U;

    bool accept(const GimbalCommandData &command, uint32_t tick);
    void refresh(uint32_t tick);

    bool isFresh() const { return m_fresh; }
    bool isFreshAt(uint32_t tick) const;
    float getTargetGimbalAbsPitchAngle() const { return m_active.targetPitch; }
    float getTargetGimbalAbsYawAngle() const { return m_active.targetYaw; }
    const float *getTargetChasisTwistLinear() const { return m_active.linear; }
    const float *getTargetChasisTwistAngular() const { return m_active.angular; }
    bool getHillyMode() const { return m_fresh && m_active.hillyMode; }
    bool getFound() const { return m_fresh && m_active.found; }
    void unsetFound() { m_active.found = false; }
    bool getShootOrNot() const { return m_fresh && m_active.shoot; }
    uint8_t getStrategyMode() const { return m_fresh ? m_active.strategyMode : 0U; }

private:
    GimbalCommandData m_pending{};
    GimbalCommandData m_active{};
    uint32_t m_pendingTick = 0U;
    bool m_hasCommand = false;
    bool m_fresh = false;
};
