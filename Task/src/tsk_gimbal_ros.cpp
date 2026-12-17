#include "crt_gimbal.hpp"
#include "drv_misc.h"
#include "drv_usb_cdc.hpp"
#include "gimbal_command.hpp"
#include "gimbal_feedforward.hpp"
#include "gimbal_ros_adapter.hpp"
#include "gimbal_ros_command.hpp"
#include "mid_microros.hpp"
#include "mid_microros_time_sync.h"
#include "tsk_microros.h"

#include <gary_msgs/msg/auto_aim.h>
#include <gary_msgs/msg/field_events.h>
#include <gary_msgs/msg/game_result.h>
#include <gary_msgs/msg/game_status.h>
#include <gary_msgs/msg/gimbal_feedforward_config.h>
#include <gary_msgs/msg/gimbal_feedforward_status.h>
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

#include <atomic>

extern Gimbal gimbal;
extern GimbalCommandState gimbalCommand;
extern BMI088 imu;

volatile GSRLMicroROSDiagnostics gsrlMicroROSDiagnostics{};

namespace
{
    USBCDCByteStream usbStream;
    GimbalROSCommandAdapter commandAdapter;
    TickType_t lastShoot      = 0U;
    TickType_t lastReferee    = 0U;
    TickType_t lastGainStatus = 0U;
    constexpr size_t JOINT_COUNT = 2U;
    // 发布请求来源，避免编码器帧拉高IMU反馈的发布频率
    std::atomic<bool> imuPublishPending{false};
    std::atomic<bool> encoderPublishPending{false};

    gary_msgs__msg__AutoAIM targetMessage{};
    gary_msgs__msg__GimbalFeedforwardConfig gainsMessage{};
    gary_msgs__msg__GimbalFeedforwardStatus gainsStatus{};
    geometry_msgs__msg__Twist velocityMessage{};
    std_msgs__msg__Bool hillyMessage{};
    std_msgs__msg__Int8 strategyMessage{};

    geometry_msgs__msg__QuaternionStamped quaternionMessage{};
    sensor_msgs__msg__JointState jointMessage{};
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
        const auto &target = *static_cast<const gary_msgs__msg__AutoAIM *>(message);
        GimbalAutoAimData command;
        // ROS的pitch方向与本工程内部约定相反
        command.pitch              = -target.pitch;
        command.pitch_velocity     = -target.pitch_velocity;
        command.pitch_acceleration = -target.pitch_acceleration;
        command.yaw                = target.yaw;
        command.yaw_velocity       = target.yaw_velocity;
        command.yaw_acceleration   = target.yaw_acceleration;
        command.found = target.target_id != gary_msgs__msg__AutoAIM__TARGET_ID0_NONE;
        // 开火只看 shoot_command，不依赖 target_id
        command.shoot = target.shoot_command == gary_msgs__msg__AutoAIM__ALLOW_SHOOT;
        command.mode  = target.vision_mode;
        command.shoot_mode = target.shoot_mode;
        gimbal.receiveAutoAimCommand(command);
        // 与旧协议一致：自瞄消息同时刷新包含 /use_hilly_pose、/strategy_mode 的控制快照
        sendCommand();
    }

    void gainsReceived(const void *message, void *)
    {
        const auto &gains = *static_cast<const gary_msgs__msg__GimbalFeedforwardConfig *>(message);
        gimbal.setFeedforwardGains({gains.yaw_kv, gains.yaw_ka, gains.pitch_kv, gains.pitch_ka},
                                   gains.request_id);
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
        sendCommand();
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
               rosidl_runtime_c__String__Sequence__init(&message.name, JOINT_COUNT) &&
               rosidl_runtime_c__String__assign(&message.name.data[0], "yaw_joint") &&
               rosidl_runtime_c__String__assign(&message.name.data[1], "pitch_joint") &&
               rosidl_runtime_c__float64__Sequence__init(&message.position, JOINT_COUNT) &&
               rosidl_runtime_c__float64__Sequence__init(&message.velocity, JOINT_COUNT);
    }

    void publishGainStatus(MicroROS &ros)
    {
        const TickType_t now = xTaskGetTickCount();
        if (static_cast<TickType_t>(now - lastGainStatus) < pdMS_TO_TICKS(100U)) {
            return;
        }
        lastGainStatus = now;
        const auto gains = gimbal.getFeedforwardGains();
        gainsStatus.request_id        = gains.request_id;
        gainsStatus.revision          = gains.revision;
        gainsStatus.accepted          = gains.accepted;
        gainsStatus.yaw_kv            = gains.requested.yaw_kv;
        gainsStatus.yaw_ka            = gains.requested.yaw_ka;
        gainsStatus.pitch_kv          = gains.requested.pitch_kv;
        gainsStatus.pitch_ka          = gains.requested.pitch_ka;
        gainsStatus.applied_yaw_kv    = gains.applied.yaw_kv;
        gainsStatus.applied_yaw_ka    = gains.applied.yaw_ka;
        gainsStatus.applied_pitch_kv  = gains.applied.pitch_kv;
        gainsStatus.applied_pitch_ka  = gains.applied.pitch_ka;
        (void)ros.publish(gainsStatus);
    }

    void publishImuFeedback(MicroROS &ros)
    {
        // 在串口发送阻塞前取一份相干快照
        taskENTER_CRITICAL();
        const uint32_t sampleCycles = imu.getSolveStartTimestamp();
        gsrlQuaternionToROS(imu.getQuaternion(), quaternionMessage.quaternion);
        shootMessage.bullet_speed = gimbal.getBulletSpeed();
        taskEXIT_CRITICAL();
        stamp(quaternionMessage.header, epochAtCycle(sampleCycles));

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

        publishGainStatus(ros);
        const TickType_t now = xTaskGetTickCount();
        if (static_cast<TickType_t>(now - lastShoot) >= pdMS_TO_TICKS(20U)) {
            lastShoot = now;
            stamp(shootMessage.header);
            (void)ros.publish(shootMessage);
        }
    }

    void publishJointState()
    {
        if ((jointMessage.position.size != JOINT_COUNT) ||
            (jointMessage.velocity.size != JOINT_COUNT)) {
            return;
        }
        Gimbal::EncoderSample sample{};
        if (!gimbal.getEncoderSample(sample)) {
            return;
        }
        jointMessage.position.data[0] = sample.yawPosition;
        jointMessage.position.data[1] = sample.pitchPosition;
        jointMessage.velocity.data[0] = sample.yawVelocity;
        jointMessage.velocity.data[1] = sample.pitchVelocity;
        stamp(jointMessage.header, sample.cycles != 0U ? epochAtCycle(sample.cycles) : 0);
        (void)gsrlMicroROS().publish(jointMessage);
    }

    void publishFeedback(void *)
    {
        const bool imuPending     = imuPublishPending.exchange(false);
        const bool encoderPending = encoderPublishPending.exchange(false);
        auto &ros                 = gsrlMicroROS();
        if (!ros.isConnected() || !ros.isTimeSynchronized()) {
            return;
        }

        const TickType_t slowStart = xTaskGetTickCount();
        if (encoderPending && gimbal.isInitComplete()) {
            publishJointState();
        }
        if (imuPending && gimbal.isInitComplete()) {
            publishImuFeedback(ros);
        }
        const TickType_t now = xTaskGetTickCount();
        if (static_cast<TickType_t>(now - lastReferee) >= pdMS_TO_TICKS(100U)) {
            lastReferee = now;
            taskENTER_CRITICAL();
            robotStatusMessage.remain_hp                     = g_referee.currentHP;
            robotStatusMessage.shooter_17mm_id1_cooling_rate = g_referee.availableHeat;
            gameStatusMessage.game_progress                  = g_referee.gameProgress;
            gameStatusMessage.stage_remain_time              = g_referee.stageRemainTime;
            taskEXIT_CRITICAL();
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
} // namespace

extern "C" void gsrlMicroROSIMUUpdated(void)
{
    imuPublishPending = true;
    gsrlMicroROS().requestPublish();
}

extern "C" void gsrlMicroROSEncoderUpdated(void)
{
    // CAN接收中断上下文：只置位并唤醒worker，发布在worker任务内完成
    encoderPublishPending = true;
    gsrlMicroROS().requestPublishFromISR();
}

extern "C" void gimbal_ros_task(void *argument)
{
    (void)argument;
    auto &ros = gsrlMicroROS();

    while (!ros.changeOutput(usbStream, "sentry_gimbal")) {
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

    REGISTER_SUB(GIMBAL_AUTO_AIM_COMMAND_TOPIC, targetMessage, gary_msgs, AutoAIM,
                 targetReceived, MicroROS::QOS_BEST_EFFORT);
    REGISTER_SUB("/auto_aim/feedforward_config", gainsMessage,
                 gary_msgs, GimbalFeedforwardConfig,
                 gainsReceived, MicroROS::QOS_DEFAULT);
    REGISTER_SUB("/cmd_vel", velocityMessage, geometry_msgs, Twist,
                 velocityReceived, MicroROS::QOS_DEFAULT);
    REGISTER_SUB("/use_hilly_pose", hillyMessage, std_msgs, Bool,
                 hillyReceived, MicroROS::QOS_DEFAULT);
    REGISTER_SUB("/strategy_mode", strategyMessage, std_msgs, Int8,
                 strategyReceived, MicroROS::QOS_DEFAULT);

    REGISTER_PUB("/auto_aim/feedforward_status", gainsStatus,
                 gary_msgs, GimbalFeedforwardStatus);
    REGISTER_PUB_QOS("/quaternion", quaternionMessage,
                     geometry_msgs, QuaternionStamped, MicroROS::QOS_SENSOR_DATA_KEEP_LAST_1);
    REGISTER_PUB("/shoot_data", shootMessage, gary_msgs, ShootData);
    REGISTER_PUB_QOS("/gimbal", jointMessage, sensor_msgs, JointState,
                     MicroROS::QOS_SENSOR_DATA_KEEP_LAST_1);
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
        !rosidl_runtime_c__String__assign(
            &quaternionMessage.header.frame_id, "gimbal_imu") ||
        !rosidl_runtime_c__String__assign(
            &shootMessage.header.frame_id, "gimbal_shooter")) {
        vTaskDelete(nullptr);
        return;
    }
    shootMessage.bullet_type = 1U;
    shootMessage.shooter_id  = 1U;
    shootMessage.bullet_freq = 0U;

    lastShoot      = xTaskGetTickCount();
    lastReferee    = lastShoot;
    lastGainStatus = lastShoot;
    while (!ros.setPublishCallback(publishFeedback)) {
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
    // Setup is complete. The micro-ROS worker now publishes directly; no
    // permanent feedback task, task-to-task publication call, or sample queue.
    vTaskDelete(nullptr);
}
