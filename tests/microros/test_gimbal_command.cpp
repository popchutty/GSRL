#include "gimbal_command.hpp"

#include <cassert>
#include <limits>

int main()
{
    GimbalCommandState state;
    state.refresh(100U);
    assert(!state.isFresh());

    GimbalCommandData command{};
    command.targetPitch = 0.25f;
    command.targetYaw = -0.5f;
    command.linear[0] = 0.75f;
    command.angular[2] = -0.25f;
    command.found = true;
    command.shoot = true;
    command.hillyMode = true;
    command.strategyMode = 3U;
    assert(state.accept(command, 100U));
    state.refresh(300U);
    assert(state.isFresh());
    assert(state.getFound());
    assert(state.getShootOrNot());
    assert(state.getHillyMode());
    assert(state.getTargetChasisTwistLinear()[0] == 0.75f);
    assert(state.getStrategyMode() == 3U);

    GimbalCommandData invalid = command;
    invalid.targetYaw = std::numeric_limits<float>::quiet_NaN();
    assert(!state.accept(invalid, 301U));
    invalid = command;
    invalid.linear[0] = std::numeric_limits<float>::infinity();
    assert(!state.accept(invalid, 301U));
    assert(!state.isFreshAt(301U));

    state.refresh(301U);
    assert(!state.isFresh());
    assert(!state.getFound());
    assert(!state.getShootOrNot());
    assert(!state.getHillyMode());
    assert(state.getTargetChasisTwistLinear()[0] == 0.0f);
    assert(state.getTargetChasisTwistAngular()[2] == 0.0f);
    assert(state.getStrategyMode() == 0U);

    GimbalCommandData unbounded = command;
    unbounded.linear[0] = 2.0f;
    assert(state.accept(unbounded, 302U));
    state.refresh(302U);
    assert(state.getTargetChasisTwistLinear()[0] == 2.0f);

    assert(state.accept(command, 0xFFFFFFF0U));
    state.refresh(0x00000010U);
    assert(state.isFresh());
}
