#include "gimbal_ros_adapter.hpp"

#include <cassert>

int main()
{
    GimbalROSCommandAdapter adapter;
    adapter.hilly(true);
    assert(!adapter.strategy(2));
    assert(!adapter.strategy(3));

    const auto &target = adapter.target(0.25f, -0.5f, 1U);
    assert(target.targetPitch == 0.25f);
    assert(target.targetYaw == -0.5f);
    assert(target.found && target.shoot && target.hillyMode);
    assert(target.strategyMode == 3U);

    const double linear[] = {1.5, -2.0, 3.0};
    const double angular[] = {-0.1, 0.2, -0.3};
    const auto &velocity = adapter.velocity(linear, angular);
    assert(velocity.linear[0] == -2.0f);
    assert(velocity.linear[1] == 1.5f);
    assert(velocity.linear[2] == 3.0f);
    assert(velocity.angular[0] == static_cast<float>(angular[0]));
    assert(velocity.angular[2] == static_cast<float>(angular[2]));
    assert(velocity.targetPitch == 0.25f && velocity.shoot);

    assert(adapter.strategy(-1));
    assert(adapter.command().strategyMode == 255U);
    adapter.hilly(false);
    assert(!adapter.command().hillyMode);
    assert(!adapter.strategy(1));
}
