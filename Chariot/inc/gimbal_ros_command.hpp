#pragma once

#include <cstdint>
#include <cstring>

struct GimbalAutoAimData {
    float pitch = 0.0f;
    float yaw = 0.0f;
    float pitch_velocity = 0.0f;
    float yaw_velocity = 0.0f;
    float pitch_acceleration = 0.0f;
    float yaw_acceleration = 0.0f;
    uint8_t shoot_mode = 0U;
    bool found = false;
    bool shoot = false;
    uint8_t mode = 0U;
};

/** Call accept/snapshotCommand/clear within the application task critical section. */
class GimbalROSCommand
{
public:
    bool accept(float pitch, float yaw, uint8_t visionMode, uint8_t shootCommand, uint32_t now)
    {
        if (!finiteAngle(pitch) || !finiteAngle(yaw)) {
            clear();
            return false;
        }
        m_data          = {};
        m_data.pitch    = pitch;
        m_data.yaw      = yaw;
        m_data.found    = true;
        m_data.shoot    = shootCommand == 1U;
        m_data.mode     = visionMode;
        m_receivedAt    = now;
        return true;
    }

    bool acceptCommand(const GimbalAutoAimData &command, uint32_t tick)
    {
        // target_id=NONE is represented by found=false; never chase its zero angles,
        // but keep its fire command so shooting follows shoot_command alone.
        if (!command.found) {
            m_data            = {};
            m_data.shoot      = command.shoot;
            m_data.mode       = command.mode;
            m_data.shoot_mode = command.shoot_mode;
            m_receivedAt      = tick;
            return true;
        }
        // The upper computer owns timestamp, freshness and ordering checks.
        if (!finiteAngle(command.pitch) || !finiteAngle(command.yaw) ||
            !finiteAngle(command.pitch_velocity) || !finiteAngle(command.yaw_velocity) ||
            !finiteAngle(command.pitch_acceleration) || !finiteAngle(command.yaw_acceleration) ||
            command.shoot_mode > 1U) {
            clear();
            return false;
        }
        m_data       = command;
        m_receivedAt = tick;
        return true;
    }

    GimbalAutoAimData snapshotCommand(uint32_t tick, uint32_t timeout,
                                      uint32_t feedforwardTimeout = 30U) const
    {
        if (static_cast<uint32_t>(tick - m_receivedAt) >= timeout) {
            return {};
        }
        GimbalAutoAimData result = m_data;
        if (!result.found) {
            // 无目标：不跟随角度，只下发开火指令（与原二进制协议 shoot_or_not 一致）
            GimbalAutoAimData shootOnly{};
            shootOnly.shoot      = result.shoot;
            shootOnly.mode       = result.mode;
            shootOnly.shoot_mode = result.shoot_mode;
            return shootOnly;
        }
        // A trusted packet fixes the absolute target until another packet arrives.
        // Never integrate velocity/acceleration while waiting for another frame.
        if (static_cast<uint32_t>(tick - m_receivedAt) >= feedforwardTimeout) {
            result.pitch_velocity = 0.0f;
            result.yaw_velocity   = 0.0f;
            result.pitch_acceleration = 0.0f;
            result.yaw_acceleration   = 0.0f;
            // Shooting follows the valid target's command; only feedforward expires.
        }
        return result;
    }

    GimbalAutoAimData snapshot(uint32_t now, uint32_t timeout) const
    {
        if (!m_data.found || static_cast<uint32_t>(now - m_receivedAt) >= timeout) {
            return {};
        }
        return m_data;
    }

    void clear() { m_data = {}; }

private:
    // Release uses -Ofast: std::isfinite may be folded away by fast-math.
    static bool finiteAngle(float value)
    {
        uint32_t bits;
        static_assert(sizeof(bits) == sizeof(value), "Requires 32-bit float");
        std::memcpy(&bits, &value, sizeof(bits));
        return (bits & 0x7f800000U) != 0x7f800000U;
    }

    GimbalAutoAimData m_data{};
    uint32_t m_receivedAt = 0U;
};
