#include "crt_gimbal.hpp"
#include "drv_usb_cdc.hpp"
#include "gimbal_command.hpp"
#include "gimbal_ros_adapter.hpp"
#include "mid_microros.hpp"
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

namespace {
USBCDCDriver usbStream;
GimbalROSCommandAdapter commandAdapter;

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
    const auto &source = *static_cast<const geometry_msgs__msg__Twist *>(message);
    const double linear[] = {source.linear.x, source.linear.y, source.linear.z};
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

void stamp(std_msgs__msg__Header &header)
{
    const int64_t nanoseconds = rmw_uros_epoch_nanos();
    if (nanoseconds <= 0) {
        return;
    }
    header.stamp.sec = static_cast<int32_t>(nanoseconds / 1000000000LL);
    header.stamp.nanosec = static_cast<uint32_t>(nanoseconds % 1000000000LL);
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
    taskENTER_CRITICAL();
    const bool ready = gimbal.m_isInitComplete;
    robotStatusMessage.remain_hp = g_referee.currentHP;
    robotStatusMessage.shooter_17mm_id1_cooling_rate = g_referee.availableHeat;
    gameStatusMessage.game_progress = g_referee.gameProgress;
    gameStatusMessage.stage_remain_time = g_referee.stageRemainTime;
    shootMessage.bullet_speed = g_referee.bulletInitialSpeed;
    if (ready) {
        const auto &euler = imu.getEulerAngle();
        const auto *quaternion = imu.getQuaternion();
        const float yaw = gimbal.getSmallYawRealAngle();
        statusMessage.pitch = euler.y;
        statusMessage.yaw = yaw;
        quaternionMessage.quaternion.x = quaternion[0];
        quaternionMessage.quaternion.y = quaternion[1];
        quaternionMessage.quaternion.z = quaternion[2];
        quaternionMessage.quaternion.w = quaternion[3];
        jointMessage.position.data[0] = yaw;
        jointMessage.position.data[1] = -euler.y;
        bigYawJointMessage.position.data[0] = gimbal.m_bigYawRealAngle;
        bigYawJointMessage.position.data[1] = -euler.y;
    }
    taskEXIT_CRITICAL();
    stamp(quaternionMessage.header);
    stamp(jointMessage.header);
    stamp(bigYawJointMessage.header);
    stamp(shootMessage.header);
    return ready;
}
} // namespace

extern "C" void gsrlMicroROSUSBReceive(const uint8_t *buffer, uint32_t length)
{
    (void)usbStream.receiveFromISR(buffer, length);
}

extern "C" void gsrlMicroROSUSBTransmitComplete(void)
{
    usbStream.transmitCompleteFromISR();
}

extern "C" void gimbal_ros_task(void *argument)
{
    (void)argument;
    auto &ros = gsrlMicroROS();

#define REGISTER_SUB(topic, storage, package, type, callback, qos)            \
    while (!ros.addSubscription(topic, storage,                          \
                                GSRL_MICROROS_MESSAGE(package, type),   \
                                callback, nullptr, qos)) {              \
        vTaskDelay(pdMS_TO_TICKS(1000U));                                \
    }
#define REGISTER_PUB(topic, storage, package, type)                         \
    while (!ros.addPublisher(topic, storage,                             \
                             GSRL_MICROROS_MESSAGE(package, type))) {    \
        vTaskDelay(pdMS_TO_TICKS(1000U));                                \
    }

    REGISTER_SUB("/autoaim/target1", targetMessage, gary_msgs, AutoAIM,
                 targetReceived, MicroROS::QOS_BEST_EFFORT);
    REGISTER_SUB("/cmd_vel", velocityMessage, geometry_msgs, Twist,
                 velocityReceived, MicroROS::QOS_DEFAULT);
    REGISTER_SUB("/use_hilly_pose", hillyMessage, std_msgs, Bool,
                 hillyReceived, MicroROS::QOS_DEFAULT);
    REGISTER_SUB("/strategy_mode", strategyMessage, std_msgs, Int8,
                 strategyReceived, MicroROS::QOS_DEFAULT);

    REGISTER_PUB("/autoaim/status", statusMessage, gary_msgs, AutoAIM);
    REGISTER_PUB("/quaternion", quaternionMessage,
                 geometry_msgs, QuaternionStamped);
    REGISTER_PUB("/joint_states", jointMessage, sensor_msgs, JointState);
    REGISTER_PUB("/big_yaw_joint_states", bigYawJointMessage,
                 sensor_msgs, JointState);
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

    if (!initJointMessage(jointMessage, "") ||
        !initJointMessage(bigYawJointMessage, "big_yaw_joint") ||
        !rosidl_runtime_c__String__assign(
            &quaternionMessage.header.frame_id, "small_yaw_quaternion")) {
        vTaskDelete(nullptr);
        return;
    }
    while (!ros.bindTransport(usbStream, "contact_node")) {
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }

    TickType_t lastWake = xTaskGetTickCount();
    unsigned int refereeCycle = 0U;
    for (;;) {
        if (ros.isConnected()) {
            if (updateFeedback()) {
                (void)ros.publish(statusMessage);
                (void)ros.publish(quaternionMessage);
                (void)ros.publish(jointMessage);
                (void)ros.publish(bigYawJointMessage);
            }
            (void)ros.publish(shootMessage);
            if (++refereeCycle == 5U) {
                refereeCycle = 0U;
                (void)ros.publish(robotStatusMessage);
                (void)ros.publish(gameStatusMessage);
            }
        }
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(20U));
    }
}
