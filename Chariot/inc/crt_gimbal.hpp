/**
 ******************************************************************************
 * @file           : crt_gimbal.hpp
 * @brief          : header file for crt_gimbal.cpp
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */

/* Define to prevent recursive inclusion -------------------------------------*/
#pragma once

/* Includes ------------------------------------------------------------------*/
#include "GSRL.hpp"
#include "alg_general.hpp"
#include "alg_pid.hpp"
#include "dvc_motor.hpp"
#include "para_gimbal.hpp"
#include "gimbal_command.hpp"
#include "gimbal_feedforward.hpp"
#include "gimbal_ros_command.hpp"
#include "std_typedef.h"
#include "dvc_vofa.hpp"
#include <atomic>
#include <cstdint>


struct RefereeData {
    // ---- CAN 0x250 ----
    volatile uint8_t  gameProgress              = 0;     // 比赛阶段 0~5
    volatile uint16_t stageRemainTime           = 0;     // 当前阶段剩余时间（秒）
    volatile uint16_t currentHP                 = 0;     // 本机器人当前血量
    volatile uint16_t availableHeat             = 0;     // 可用热量（热量上限 − 当前热量）
    // ---- CAN 0x251 ----
    volatile uint16_t allowedBulletAmount       = 0;     // 允许发弹量
    volatile uint8_t  shootOutput               = 0;     // shooter口输出
    volatile uint32_t eventData                 = 0;     // 场地事件数据原始值
    // ---- eventData 解析字段 ----
    volatile bool     isOwnRechargeAreaOccupied    = false; // bit 0:   己方补给区占领状态，1为已占领
    volatile uint8_t  stateOfOwnSmallEnergyMachine = 0;     // bit 3-4: 己方小能量机关：0未激活，1已激活，2正在激活
    volatile uint8_t  stateOfOwnBigEnergyMachine   = 0;     // bit 5-6: 己方大能量机关：0未激活，1已激活，2正在激活
    volatile uint8_t  ownCentralHighlandStatus      = 0;     // bit 7-8: 己方中央高地占领状态：1被己方占领，2被对方占领
    volatile uint8_t  ownTrapezoidHighlandStatus    = 0;     // bit 9-10: 己方梯形高地占领状态，1为已占领
    volatile uint16_t enemyDartLastHitTime          = 0;     // bit 11-19: 对方飞镖最后击中己方前哨站/基地的时间（0-420，开局默认0）
    volatile uint8_t  enemyDartLastHitTarget        = 0;     // bit 20-22: 对方飞镖击中目标：0默认，1前哨站，2基地固定，3基地随机固定，4基地随机移动，5基地末端移动
    volatile uint8_t  centerBuffZoneStatus          = 0;     // bit 23-24: 中心增益点占领状态：0未占领，1被己方，2被对方，3双方（仅RMUL）
    volatile uint8_t  ownFortressBuffZoneStatus     = 0;     // bit 25-26: 己方堡垒增益点占领状态：0未占领，1被己方，2被对方，3双方
    volatile uint8_t  ownOutpostBuffZoneStatus      = 0;     // bit 27-28: 己方前哨站增益点占领状态：0未占领，1被己方，2被对方
    volatile bool     isOwnBaseBuffZoneOccupied     = false; // bit 29: 己方基地增益点占领状态，1为已占领
    // ---- CAN 0x252 ----（弹丸初速度抢发，底盘按 shoot_seq 变化推送）
    volatile float    bulletInitialSpeed             = 0.0f;  // 上一发弹丸初速度 m/s
    volatile uint8_t  bulletShooterNumber            = 0;     // 发射机构编号
    volatile uint8_t  bulletShootSeq                 = 0;     // 发弹序号（裁判系统 shoot_seq）
};
extern RefereeData g_referee;

/* Exported types ------------------------------------------------------------*/
class Buzzer;

class Gimbal
{
public:
    using Vector3f = GSRLMath::Vector3f;
    // 云台模式
    enum GimbalMode : uint8_t {
        GIMBAL_NO_FORCE = 0,
        CALIBRATION,
        MANUAL_CONTROL,
        AUTO_CONTROL
    };
    enum AutoControlVariant : uint8_t {
        AUTO_VARIANT_NORMAL = 0,
        AUTO_VARIANT_HILLY
    };
    // 底盘模式
    enum ChassisMode : uint8_t {
        CHASSIS_NO_FORCE = 0,
        NO_FOLLOW,
        FOLLOW_GIMBAL,
        SPINNING,
        HILLY_FOLLOW_BIG_YAW,
        NAVI_CONTROL,
        SPINNING_TWO
    };
    // 发射机构电机状态
    enum FrictionMotorState : uint8_t {
        SHOOT_NO_FORCE = 0, // 无力（openloop 0）
        SHOOT_STOP,         // 停止（闭环锁 0 速）
        SHOOT_FIRING        // 发射（闭环目标速度）
    };
    // 发射模式
    enum ShootingMode : uint8_t {
        SHOOTING_BURST = 0, // 连续单发模式
        SHOOTING_SINGLE     // 单发模式
    };
    // 单发零点校准状态
    enum SingleCalibState : uint8_t {
        SINGLE_CALIB_IDLE = 0,  // 未校准
        SINGLE_CALIB_REVERSING, // 校准中（反向旋转）
        SINGLE_CALIB_DONE       // 校准完成
    };
    // 云台编码器（yaw/pitch）单帧采样
    struct EncoderSample {
        fp32 yawPosition;   // rad
        fp32 yawVelocity;   // rad/s
        fp32 pitchPosition; // rad
        fp32 pitchVelocity; // rad/s
        uint32_t cycles;    // 本帧解析时刻的DWT计数，0表示尚未收到编码器数据
    };

public:
    // 电机
    MotorLKMG *m_bigYawMotor;
    MotorGM6020 *m_smallYawMotor;
    CascadePID  *m_smallYawPID;
    MotorDM4310 *m_pitchMotor;
    MotorM3508 *m_rammerMotor;
    MotorM3508 *m_frictionLeftMotor;
    MotorM3508 *m_frictionRightMotor;
    // IMU
    IMU *imu;
    // Latest chassis command delivered by micro-ROS.
    GimbalCommandState *m_command;
    // 视觉自瞄指令快照
    GimbalROSCommand m_rosCommand;
    GimbalAutoAimData m_autoAim;
    GimbalFF::GainState m_feedforwardGains;
    GimbalFF::Gains m_appliedGains;
    GimbalFF::ControllerState m_yawFF;
    GimbalFF::ControllerState m_pitchFF;
    uint8_t m_visionMode      = 0U;
    uint8_t m_visionShootMode = 0U;
    GimbalMode m_gimbalMode;
    DR16RemoteControl m_remoteControl;// 遥控器
    ChassisMode m_chassisMode;
    AutoControlVariant m_autoControlVariant = AUTO_VARIANT_NORMAL;
    Vector3f m_gimbalTargetSpeed;  // 云台坐标系下的目标速度
    Vector3f m_chassisTargetSpeed; // 底盘坐标系下的目标速度
    SimplePID m_chassisFollowPID;       // 底盘跟随PID控制器
    FrictionMotorState m_frictionMotorState = SHOOT_NO_FORCE;
//调试系统
    Vofa<9> *m_vofa;//VoFa
    Buzzer *m_buzzer;
public:
    fp32 m_originSmallYawAngle;
    fp32 m_smallYawRealAngle;
    fp32 m_bigYawRealAngle;
    fp32 m_smallYawMotorEncoderAngle;
    fp32 m_bigYawMotorEncoderAngle;
    fp32 m_targetYawAngle;             // 总云台指向角度
    fp32 m_targetPitchAngle;           // 遥控器直接赋予的Pitch角度
    fp32 m_bigYawControlTargetAngle;   // 大电机目标角度
    fp32 m_smallYawControlTargetAngle; // 小电机目标角度
    fp32 m_differenceValueBetweenSmallAndBigYaw;
    fp32 m_bigYawMotorErrorAngle;
    fp32 m_smallYawMotorErrorAngle;
    fp32 m_gimbalPitchTargetAngle; // 云台Pitch目标角度,先不动，留给视觉当接口用
    fp32 m_pitchMotorEncoderAngle; // Pitch电机编码器角度
    fp32 m_pitchRealAngle;         // Pitch真实角度
    fp32 m_pitchMotorTargetAngle;  // Pitch电机角度目标
    fp32 m_bigYawSmoothedTarget   = 0.0f;  // 大Yaw一阶跟随目标（成员变量，hilly模式下同步更新）
    fp32 m_autoYawTargetFiltered     = 0.0f;  // 自动瞄准yaw目标一阶低通状态
    bool m_autoYawTargetFilterInited = false;
    fp32 m_chassisAcceleration; //底盘加速度
    // 标志位
    std::atomic<bool> m_isInitComplete;
    bool     m_bigYawSmoothedTargetInited = false;
    bool m_isInChassisDeadzone = false; // 迟滞死区状态
    //--------------------------------发射系统--------------------------------
    bool m_frictionState = false; // false: 停止 true: 启动
    bool m_isFiring = false;
    ShootingMode m_shootingMode = SHOOTING_BURST;
    // 连续单发：请求为电平时逐发步进，位置单位为电机圈数
    bool m_burstPositionValid = false;
    bool m_rammerStepActive = false;
    fp32 m_burstShotIntervalElapsed = 0.0f;
    fp32 m_burstTargetRevolutions = 0.0f;
    // 单发模式相关量
    SingleCalibState m_singleCalibState = SINGLE_CALIB_IDLE;
    fp32 m_singleShotTargetRevolutions = 0.0f;
    bool m_lastShootRequest = false;
    bool m_singleCalibStallTimerActive = false;
    uint32_t m_singleCalibStallTimestamp = 0U;
    uint8_t m_singleStuckState = 0U;
    uint32_t m_singleStuckTimestamp = 0U;
    fp32 m_singleStuckPosition = 0.0f;
    fp32 m_singleShotIntervalElapsed = 0.0f;
    bool m_singleRegridPending = false;
    // 拨弹轮串级角度PID（单发/连续单发）
    SimplePID::PIDParam m_rammerSpeedPIDParam = {
        RAMMER_INNER_KP,
        RAMMER_INNER_KI,
        RAMMER_INNER_KD,
        RAMMER_INNER_OUT_LIMIT,
        RAMMER_INNER_IOUT_LIMIT};
    SimplePID m_rammerSpeedPID{SimplePID::PID_POSITION, m_rammerSpeedPIDParam};
    CascadePID::PIDParam m_rammerAngleOuterParam = {
        RAMMER_OUTER_KP,
        RAMMER_OUTER_KI,
        RAMMER_OUTER_KD,
        RAMMER_OUTER_OUT_LIMIT,
        RAMMER_OUTER_IOUT_LIMIT};
    CascadePID::PIDParam m_rammerAngleInnerParam = {
        RAMMER_INNER_KP,
        RAMMER_INNER_KI,
        RAMMER_INNER_KD,
        RAMMER_INNER_OUT_LIMIT,
        RAMMER_INNER_IOUT_LIMIT};
    CascadePID m_rammerAnglePID{m_rammerAngleOuterParam, m_rammerAngleInnerParam};
    uint32_t m_lastLoopTimestamp = 0U;
    fp32 m_loopDeltaTime         = 0.0f;
    uint32_t m_encoderSampleCycles = 0U;
    //--------------------------------调试--------------------------------
    bool isUsingDebugging = false;
    fp32 m_frequency = 0.1;
    fp32 m_peakValue = 1;
    fp32 m_phase = 0;
    fp32 m_output;
    fp32 m_howLongDidIFuckingMove = 0;
    fp32 m_errorIntegral[7] = {0};

    bool m_shoot_test;

public:
      Gimbal(MotorLKMG *bigYawMotor,
        MotorGM6020 *smallYawMotor,
        MotorDM4310 *pitchMotor,
        SimplePID *chassisFollowPID, 
        MotorM3508 *rammerMotor, 
        MotorM3508 *frictionLeftMotor, 
        MotorM3508 *frictionRightMotor,
        IMU *imuPtr, 
        GimbalCommandState *command,
        Buzzer *buzzerPtr,
        Vofa<9> *vofa, 
        CascadePID *smallYawPID = nullptr);
    void init();
    void controlLoop();
    void imuGetYawAngleLoop();
    void vofaSendingLoop();
    fp32 getSmallYawRealAngle() const { return m_smallYawRealAngle; }
    bool isInitComplete() const { return m_isInitComplete.load(); }
    // 返回true表示本帧来自云台编码器（小yaw/大yaw/pitch）
    bool receiveGimbalMotorDataFromISR(const can_rx_message_t *rxMessage);
    void receiveRemoteControlDataFromISR(const uint8_t *rxData, uint16_t length);
    void receiveChassisDataFromISR(const can_rx_message_t *rxMessage);
    void receiveAutoAimCommand(const GimbalAutoAimData &command);
    void setFeedforwardGains(const GimbalFF::Gains &gains, uint32_t requestId);
    GimbalFF::GainState getFeedforwardGains() const;
    bool getEncoderSample(EncoderSample &sample) const;
    fp32 getBulletSpeed() const;
    void testSpining();
    void transmitMotorControlData();
    void transmitSmallYawMotorControlData();
    void transmitPitchMotorControlData();
    void testForRemoteControl();
    void testForFollowingError();

private:
    void modeSelect();
    void chassisModeSelect();
    void yawControl();
    void pitchControl();
    void chassisControl();
    void setSmallYawTargetAngle(const fp32 targetAngle);
    void setBigYawTargetAngle(const fp32 targetAngle);
    fp32 filterAutoYawTarget(const fp32 target);
    void setExternalPIDMessageToYawMotors();
    void setExternalPIDMessageToYawMotorsWithDeadSmallYawAndControlBigYawDirectly();
    void setPitchExternalPIDMessageToPitchMotor();
    // 云台角度数学计算
    void getSmallYawMotorEncoderAngle();
    void getBigYawMotorEncoderAngle();
    void calculateSmallYawRealAngle();
    void calculateBigYawRealAngle();
    void calculateContoledAnglesData();
    void calculateControledAnglesDataWithDeadSmallYawAndControlBigYawDirectly();
    void calculateAllAnglesData();
    void calculateAllAnglesDataWithDeadSmallYawAndControlBigYawDirectly();
    //前馈数学计算
    void calculateChassisAcceleration(); //计算底盘加速度（用于大yaw前馈）
    void caculateBigYawFeedForward(); //计算大yaw前馈
    // IMU
    void getIMUAttitude();
    // 遥控器
    void getTargetAngleFromRemoteControl();
    // 上下C板通信
    void transmitChassisControlData();
    inline void convertGimbalTargetSpeedToChassisTargetSpeed();
    void playMotorStatusTone();
    //--------------------------------发射系统--------------------------------
    void shootPlan();
    void shootControl();
    void switchToShootingMode(ShootingMode mode);
    bool rammerCalibrate();
    void burstRammerControl();
    void singleShotRammerControl();
    void rammerStuckDetect(fp32 target);
    void rammerStuckRevert();
    fp32 rammerRegridTarget(fp32 current);
    inline fp32 rcStickDeadZoneFilter(const fp32 &rcStickValue);
    void rammerStuckControl();
};

/* Exported constants --------------------------------------------------------*/

/* Exported macro ------------------------------------------------------------*/

/* Exported functions prototypes ---------------------------------------------*/

/* Defines -------------------------------------------------------------------*/
