#pragma once

#include "alg_pid.hpp"
#include <cstdint>
#include <cstring>

namespace GimbalFF {
inline bool finite(float x)
{
    uint32_t b;
    std::memcpy(&b, &x, 4);
    return (b & 0x7f800000U) != 0x7f800000U;
}

struct Gains {
    float yaw_kv   = 1.0f;
    float yaw_ka   = 0.0f;
    float pitch_kv = 1.0f;
    float pitch_ka = 0.0f;
};

inline bool valid(const Gains &g)
{
    return finite(g.yaw_kv) && finite(g.yaw_ka) &&
           finite(g.pitch_kv) && finite(g.pitch_ka);
}

// Access the whole state under the application's task critical section.
struct GainState {
    Gains requested{};
    Gains applied{};
    uint32_t request_id = 0U;
    uint32_t revision   = 0U;
    bool accepted       = true;

    bool set(const Gains &g, uint32_t id)
    {
        request_id = id;
        accepted   = valid(g);
        if (accepted) {
            requested = g;
            applied   = g;
            ++revision;
        }
        return accepted;
    }
};

class ControllerState
{
public:
    void reset() {}

    float calculate(CascadePID &pid, const float *feedback, float velocity, float acceleration,
                    float kv, float ka, float sign)
    {
        if (!finite(feedback[0]) || !finite(feedback[1]) || !finite(velocity) ||
            !finite(acceleration) || !finite(kv) || !finite(ka)) {
            return 0.0f;
        }
        const float pidTorque = pid.controllerCalculate(0.0f, feedback, 2);
        const float torque    = pidTorque + sign * (kv * velocity + ka * acceleration);
        return finite(torque) ? torque : 0.0f;
    }
};
} // namespace GimbalFF
