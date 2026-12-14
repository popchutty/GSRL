#include "crt_gimbal.hpp"
#include "drv_misc.h"
#include "drv_usb_cdc.hpp"
#include "gimbal_command.hpp"
#include "gimbal_ros_adapter.hpp"
#include "mid_microros.hpp"
#include "mid_microros_time_sync.h"
#include "tsk_microros.h"

#include <gary_msgs/msg/auto_aim.h>
#include <gary_msgs/msg/field_events.h>
#include <gary_msgs/msg/game_result.h>
#include <gary_msgs/msg/game_status.h>
#include <gary_msgs/msg/robot_buff.h>
#include <gary_msgs/msg/robot_hp.h>
#include <gary_msgs/msg/robot_position.h>
#include <gary_msgs/msg/robot_status.h>
#include <gary_msgs/msg/shoot_data.h>
#include <geometry_msgs/msg/quaternion_stamped.h>
#include <geometry_msgs/msg/twist.h>
#include <rmw_microros/time_sync.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>
#include <rosidl_runtime_c/string_functions.h>
#include <sensor_msgs/msg/joint_state.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/int8.h>
#include <tf2_msgs/msg/tf_message.h>

extern Gimbal gimbal;
extern GimbalCommandState gimbalCommand;
extern BMI088 imu;

volatile GSRLMicroROSDiagnostics gsrlMicroROSDiagnostics{};

namespace
{
    USBCDCByteStream usbStream;
    GimbalROSCommandAdapter commandAdapter;
    TickType_t lastShoot   = 0U;
    TickType_t lastReferee = 0U;

    gary_msgs__msg__AutoAIM targetMessage{};
    geometry_msgs__msg__Twist velocityMessage{};
    std_msgs__msg__Bool hillyMessage{};
    std_msgs__msg__Int8 strategyMessage{};

    gary_msgs__msg__AutoAIM statusMessage{};
    geometry_msgs__msg__QuaternionStamped quaternionMessage{};
    sensor_msgs__msg__JointState jointMessage{};
    sensor_msgs__msg__JointState bigYawJointMessage{};
    gary_msgs__msg__ShootData shootMessage{};
    gary_msgs__msg__RobotStatus robotStatusMessage{};
    gary_msgs__msg__RobotHP robotHpMessage{};
    gary_msgs__msg__GameStatus gameStatusMessage{};
    gary_msgs__msg__GameResult gameResultMessage{};
    gary_msgs__msg__FieldEvents fieldEventsMessage{};
    gary_msgs__msg__RobotBuff robotBuffMessage{};
    gary_msgs__msg__RobotPosition robotPositionMessage{};
    tf2_msgs__msg__TFMessage tfMessage{};

    void sendCommand()
    {
        (void)gimbalCommand.accept(commandAdapter.command(), xTaskGetTickCount());
    }

    void targetReceived(const void *message, void *)
    {
        const auto &source = *static_cast<const gary_msgs__msg__AutoAIM *>(message);
        commandAdapter.target(source.pitch, source.yaw, source.shoot_command);
        sendCommand();
    }

    void velocityReceived(const void *message, void *)
    {
        const auto &source     = *static_cast<const geometry_msgs__msg__Twist *>(message);
        const double linear[]  = {source.linear.x, source.linear.y, source.linear.z};
        const double angular[] = {source.angular.x, source.angular.y, source.angular.z};
        commandAdapter.velocity(linear, angular);
        sendCommand();
    }

    void hillyReceived(const void *message, void *)
    {
        commandAdapter.hilly(static_cast<const std_msgs__msg__Bool *>(message)->data);
    }

    void strategyReceived(const void *message, void *)
    {
        if (commandAdapter.strategy(
                static_cast<const std_msgs__msg__Int8 *>(message)->data)) {
            sendCommand();
        }
    }

    void stamp(std_msgs__msg__Header &header, int64_t nanoseconds)
    {
        if (nanoseconds <= 0) {
            return;
        }
        header.stamp.sec     = static_cast<int32_t>(nanoseconds / 1000000000LL);
        header.stamp.nanosec = static_cast<uint32_t>(nanoseconds % 1000000000LL);
    }

    void stamp(std_msgs__msg__Header &header)
    {
        stamp(header, rmw_uros_epoch_nanos());
    }

    int64_t epochAtCycle(uint32_t sampleCycles)
    {
        // Bracket the epoch read so the DWT reference represents the middle of
        // the local time read instead of its beginning or end.
        const uint32_t beforeCycles    = DWT_GetTimestamp();
        const int64_t epochNanoseconds = rmw_uros_epoch_nanos();
        const uint32_t afterCycles     = DWT_GetTimestamp();
        if (epochNanoseconds <= 0 || SystemCoreClock == 0U) {
            return epochNanoseconds;
        }

        const uint32_t epochCycles =
            beforeCycles + static_cast<uint32_t>((afterCycles - beforeCycles) / 2U);
        const uint32_t elapsedCycles = epochCycles - sampleCycles;
        const uint64_t elapsedNanoseconds =
            static_cast<uint64_t>(elapsedCycles) * 1000000000ULL / SystemCoreClock;
        return epochNanoseconds - microros_duration_to_epoch_nanos(static_cast<int64_t>(elapsedNanoseconds));
    }

    bool initJointMessage(sensor_msgs__msg__JointState &message,
                          const char *frame)
    {
        return rosidl_runtime_c__String__assign(&message.header.frame_id, frame) &&
               rosidl_runtime_c__String__Sequence__init(&message.name, 2U) &&
               rosidl_runtime_c__String__assign(&message.name.data[0], "yaw_joint") &&
               rosidl_runtime_c__String__assign(&message.name.data[1], "pitch_joint") &&
               rosidl_runtime_c__float64__Sequence__init(&message.position, 2U);
    }

    bool updateFeedback()
    {
        uint32_t solveStartTimestamp = 0U;
        taskENTER_CRITICAL();
        const bool ready                                 = gimbal.m_isInitComplete;
        robotStatusMessage.remain_hp                     = g_referee.currentHP;
        robotStatusMessage.shooter_17mm_id1_cooling_rate = g_referee.availableHeat;
        gameStatusMessage.game_progress                  = g_referee.gameProgress;
        gameStatusMessage.stage_remain_time              = g_referee.stageRemainTime;
        shootMessage.bullet_speed                        = g_referee.bulletInitialSpeed;
        if (ready) {
            const auto &euler      = imu.getEulerAngle();
            const auto *quaternion = imu.getQuaternion();
            const float yaw        = gimbal.getSmallYawRealAngle();
            solveStartTimestamp    = imu.getSolveStartTimestamp();
            statusMessage.pitch    = euler.y;
            statusMessage.yaw      = yaw;
            gsrlQuaternionToROS(quaternion, quaternionMessage.quaternion);
            jointMessage.position.data[0]       = yaw;
            jointMessage.position.data[1]       = -euler.y;
            bigYawJointMessage.position.data[0] = gimbal.m_bigYawRealAngle;
            bigYawJointMessage.position.data[1] = -euler.y;
        }
        taskEXIT_CRITICAL();
        const int64_t solveStartNanoseconds = epochAtCycle(solveStartTimestamp);
        stamp(quaternionMessage.header, solveStartNanoseconds);
        jointMessage.header.stamp       = quaternionMessage.header.stamp;
        bigYawJointMessage.header.stamp = quaternionMessage.header.stamp;
        return ready;
    }

    void publishFeedback(void *)
    {
        auto &ros = gsrlMicroROS();
        if (ros.isConnected() && ros.isTimeSynchronized()) {
            const bool ready = updateFeedback();
            if (ready) {
                const TickType_t start   = xTaskGetTickCount();
                const bool sent          = ros.publish(quaternionMessage);
                const TickType_t elapsed = xTaskGetTickCount() - start;
                ++gsrlMicroROSDiagnostics.feedbackAttempts;
                if (!sent) {
                    ++gsrlMicroROSDiagnostics.feedbackFailures;
                }
                gsrlMicroROSDiagnostics.feedbackLastTicks = elapsed;
                if (elapsed > gsrlMicroROSDiagnostics.feedbackMaxTicks) {
                    gsrlMicroROSDiagnostics.feedbackMaxTicks = elapsed;
                }
            }
            const TickType_t slowStart = xTaskGetTickCount();
            const TickType_t now       = xTaskGetTickCount();
            if (static_cast<TickType_t>(now - lastShoot) >= pdMS_TO_TICKS(20U)) {
                lastShoot = now;
                stamp(shootMessage.header);
                if (ready) {
                    (void)ros.publishBatch(statusMessage, jointMessage,
                                           bigYawJointMessage, shootMessage);
                } else {
                    (void)ros.publish(shootMessage);
                }
            }
            if (static_cast<TickType_t>(now - lastReferee) >= pdMS_TO_TICKS(100U)) {
                lastReferee = now;
                (void)ros.publishBatch(robotStatusMessage, gameStatusMessage);
            }
            const TickType_t slowElapsed          = xTaskGetTickCount() - slowStart;
            gsrlMicroROSDiagnostics.slowLastTicks = slowElapsed;
            if (slowElapsed > gsrlMicroROSDiagnostics.slowMaxTicks) {
                gsrlMicroROSDiagnostics.slowMaxTicks = slowElapsed;
            }
            const auto &usbStats                = usbStream.statistics();
            gsrlMicroROSDiagnostics.usbWrites   = usbStats.writes;
            gsrlMicroROSDiagnostics.usbBytes    = usbStats.bytes;
            gsrlMicroROSDiagnostics.usbWaitMs   = usbStats.waitMs;
            gsrlMicroROSDiagnostics.usbFailures = usbStats.failures;
        }
    }
} // namespace

extern "C" void gsrlMicroROSIMUUpdated(void)
{
    gsrlMicroROS().requestPublish();
}

extern "C" void gimbal_ros_task(void *argument)
{
    (void)argument;
    auto &ros = gsrlMicroROS();

    while (!ros.changeOutput(usbStream, "contact_node")) {
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }

#define REGISTER_SUB(topic, storage, package, type, callback, qos)    \
    while (!ros.addSubscription(topic, storage,                       \
                                GSRL_MICROROS_MESSAGE(package, type), \
                                callback, nullptr, qos)) {            \
        vTaskDelay(pdMS_TO_TICKS(1000U));                             \
    }
#define REGISTER_PUB_QOS(topic, storage, package, type, qos)               \
    while (!ros.addPublisher(topic, storage,                               \
                             GSRL_MICROROS_MESSAGE(package, type), qos)) { \
        vTaskDelay(pdMS_TO_TICKS(1000U));                                  \
    }
#define REGISTER_PUB(topic, storage, package, type) \
    REGISTER_PUB_QOS(topic, storage, package, type, MicroROS::QOS_DEFAULT)

    REGISTER_SUB("/autoaim/target1", targetMessage, gary_msgs, AutoAIM,
                 targetReceived, MicroROS::QOS_BEST_EFFORT);
    REGISTER_SUB("/cmd_vel", velocityMessage, geometry_msgs, Twist,
                 velocityReceived, MicroROS::QOS_DEFAULT);
    REGISTER_SUB("/use_hilly_pose", hillyMessage, std_msgs, Bool,
                 hillyReceived, MicroROS::QOS_DEFAULT);
    REGISTER_SUB("/strategy_mode", strategyMessage, std_msgs, Int8,
                 strategyReceived, MicroROS::QOS_DEFAULT);

    REGISTER_PUB_QOS("/autoaim/status", statusMessage, gary_msgs, AutoAIM,
                     MicroROS::QOS_SENSOR_DATA_KEEP_LAST_1);
    REGISTER_PUB_QOS("/quaternion", quaternionMessage,
                     geometry_msgs, QuaternionStamped, MicroROS::QOS_SENSOR_DATA_KEEP_LAST_1);
    REGISTER_PUB_QOS("/joint_states", jointMessage, sensor_msgs, JointState,
                     MicroROS::QOS_SENSOR_DATA_KEEP_LAST_1);
    REGISTER_PUB_QOS("/big_yaw_joint_states", bigYawJointMessage,
                     sensor_msgs, JointState, MicroROS::QOS_SENSOR_DATA_KEEP_LAST_1);
    REGISTER_PUB("/shoot_data", shootMessage, gary_msgs, ShootData);
    REGISTER_PUB("/referee/robot_status", robotStatusMessage,
                 gary_msgs, RobotStatus);
    REGISTER_PUB("/referee/robot_hp", robotHpMessage, gary_msgs, RobotHP);
    REGISTER_PUB("/referee/game_status", gameStatusMessage,
                 gary_msgs, GameStatus);
    REGISTER_PUB("/referee/game_result", gameResultMessage,
                 gary_msgs, GameResult);
    REGISTER_PUB("/referee/field_events", fieldEventsMessage,
                 gary_msgs, FieldEvents);
    REGISTER_PUB("/referee/robot_buff", robotBuffMessage,
                 gary_msgs, RobotBuff);
    REGISTER_PUB("/referee/robot_position", robotPositionMessage,
                 gary_msgs, RobotPosition);
    REGISTER_PUB("/tf", tfMessage, tf2_msgs, TFMessage);

#undef REGISTER_SUB
#undef REGISTER_PUB
#undef REGISTER_PUB_QOS

    if (!initJointMessage(jointMessage, "") ||
        !initJointMessage(bigYawJointMessage, "big_yaw_joint") ||
        !rosidl_runtime_c__String__assign(
            &quaternionMessage.header.frame_id, "small_yaw_quaternion")) {
        vTaskDelete(nullptr);
        return;
    }

    lastShoot   = xTaskGetTickCount();
    lastReferee = lastShoot;
    while (!ros.setPublishCallback(publishFeedback)) {
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
    // Setup is complete. The micro-ROS worker now publishes directly; no
    // permanent feedback task, task-to-task publication call, or sample queue.
    vTaskDelete(nullptr);
}
