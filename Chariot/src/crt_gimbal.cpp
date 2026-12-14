/**
 ******************************************************************************
 * @file           : crt_gimbal.cpp
 * @brief          : 云台控制
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */
/* Includes ------------------------------------------------------------------*/
#include "crt_gimbal.hpp"
#include "Eigen/src/Geometry/Homogeneous.h"
#include "alg_general.hpp"
#include "dvc_buzzer.hpp"
#include "dvc_motor.hpp"
#include "stm32f4xx_hal_def.h"
#include "tsk_isr.hpp"
#include "drv_misc.h"
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdint.h>

/* Typedef -------------------------------------------------------------------*/

/* Define --------------------------------------------------------------------*/
namespace
{
    constexpr uint16_t LOW_HEAT_UPPER_THRESHOLD = 120U; // 可用热量高于该值时维持满速
    constexpr uint16_t LOW_HEAT_LOWER_THRESHOLD = 30U;  // 可用热量低于该值时限制到最低速
    constexpr fp32 LOW_HEAT_SPEED_RATIO         = 0.0f; // 最低速比例

    // 自动发射热量滞回阈值（避免阈值附近频繁开/关）
    constexpr uint16_t AUTO_SHOOT_HEAT_ON_THRESHOLD  = 30U; // 可用热量 ≥ 该值时允许开始发射
    constexpr uint16_t AUTO_SHOOT_HEAT_OFF_THRESHOLD = 10U; // 可用热量 ≤ 该值时停止发射

    // the buzzer tune duration ms
    constexpr uint32_t MOTOR_STATUS_SLOT_MS  = 400U;
    constexpr uint32_t MOTOR_STATUS_PAUSE_MS = 4000U;

    inline fp32 getHeatBasedRammerSpeedRatio(const uint16_t availableHeat)
    {
        if (LOW_HEAT_UPPER_THRESHOLD <= LOW_HEAT_LOWER_THRESHOLD) {
            return 1.0f;
        }

        if (availableHeat >= LOW_HEAT_UPPER_THRESHOLD) {
            return 1.0f;
        }
        if (availableHeat <= LOW_HEAT_LOWER_THRESHOLD) {
            return LOW_HEAT_SPEED_RATIO;
        }

        const fp32 heatNorm =
            static_cast<fp32>(availableHeat - LOW_HEAT_LOWER_THRESHOLD) /
            static_cast<fp32>(LOW_HEAT_UPPER_THRESHOLD - LOW_HEAT_LOWER_THRESHOLD);
        const fp32 clampedHeatNorm =
            (heatNorm < 0.0f) ? 0.0f : ((heatNorm > 1.0f) ? 1.0f : heatNorm);
        return LOW_HEAT_SPEED_RATIO +
               (1.0f - LOW_HEAT_SPEED_RATIO) * clampedHeatNorm;
    }
}

/* Macro ---------------------------------------------------------------------*/

/* Debug watch variables -----------------------------------------------------*/
volatile uint8_t dbg_gimbalMode         = 0; // 0=NO_FORCE 1=CALIBRATION 2=MANUAL_CONTROL 3=AUTO_CONTROL
volatile uint8_t dbg_frictionMotorState = 0; // 0=NO_FORCE 1=STOP 2=FIRING
volatile uint8_t dbg_rammerMotorState   = 0; // 0=NO_FORCE 1=STOP 2=FIRING
volatile fp32 dbg_targetYawAngle        = 0; // 当前目标Yaw角（rad）

/* Variables -----------------------------------------------------------------*/
RefereeData g_referee;

/* Function prototypes -------------------------------------------------------*/

/* User code -----------------------------------------------------------------*/

/******************************************************************************
 *                            Gimbal类实现
 ******************************************************************************/

Gimbal::Gimbal(MotorLKMG *bigYawMotor, MotorGM6020 *smallYawMotor, MotorDM4310 *pitchMotor, SimplePID *chassisFollowPID, MotorM3508 *rammerMotor, MotorM3508 *frictionLeftMotor, MotorM3508 *frictionRightMotor, IMU *imuPtr, GimbalCommandState *command, Buzzer *buzzerPtr, Vofa<9> *vofa, CascadePID *smallYawPID)
    : m_bigYawMotor(bigYawMotor),
      m_smallYawMotor(smallYawMotor),
      m_smallYawPID(smallYawPID),
      m_pitchMotor(pitchMotor),
      m_rammerMotor(rammerMotor),
      m_frictionLeftMotor(frictionLeftMotor),
      m_frictionRightMotor(frictionRightMotor),
      imu(imuPtr),
      m_command(command),
      m_gimbalMode(CALIBRATION),
      m_remoteControl(),
      m_chassisMode(CHASSIS_NO_FORCE),
      m_gimbalTargetSpeed(0),
      m_chassisTargetSpeed(0),
      m_chassisFollowPID(*chassisFollowPID),
      m_vofa(vofa),
      m_buzzer(buzzerPtr),
      m_originSmallYawAngle(0.0f),
      m_smallYawRealAngle(0.0f),
      m_bigYawRealAngle(0.0f),
      m_smallYawMotorEncoderAngle(0.0f),
      m_bigYawMotorEncoderAngle(0.0f),
      m_targetYawAngle(0.0f),
      m_targetPitchAngle(0.0f),
      m_bigYawControlTargetAngle(0.0f),
      m_smallYawControlTargetAngle(0.0f),
      m_differenceValueBetweenSmallAndBigYaw(0.0f),
      m_bigYawMotorErrorAngle(0.0f),
      m_smallYawMotorErrorAngle(0.0f),
      m_gimbalPitchTargetAngle(0.0f),
      m_pitchMotorEncoderAngle(0.0f),
      m_pitchRealAngle(0.0f),
      m_pitchMotorTargetAngle(0.0f),
      m_isInitComplete(false)
{
}

void Gimbal::init()
{
    DWT_Init();
    CAN_Init(&hcan1, can1RxCallback);                                      
    CAN_Init(&hcan2, can2RxCallback);
    UART_Init(&huart3, dr16RxCallback, 18);
    m_vofa->Init();
    // 初始化IMU
    for (int attempt = 0; attempt < 5; ++attempt) {
        if (imu->init()) {
            m_isInitComplete = true;
            return;
        }
        vTaskDelay(200);
    }
    m_isInitComplete = false;
}

/******************************************************************************
 *                            控制逻辑
 ******************************************************************************/
void Gimbal::controlLoop()
{
    if (!m_isInitComplete) return;
    m_command->refresh(xTaskGetTickCount());
    modeSelect();
    getTargetAngleFromRemoteControl();
    shootPlan();
    pitchControl();
    yawControl();
    chassisControl();
    shootControl();
    transmitMotorControlData();
    transmitChassisControlData();
    playMotorStatusTone();

    // 统一同步调试监看变量，便于LiveWatch读取成员状态
    dbg_gimbalMode     = static_cast<uint8_t>(m_gimbalMode);
    dbg_targetYawAngle = m_targetYawAngle;
}

void Gimbal::playMotorStatusTone()
{
    if (m_buzzer == nullptr) {
        return;
    }

    const bool isControlMsgOnline =
        (m_command != nullptr) && m_command->isFresh();

    const bool monitoredStatus[] = {
        m_bigYawMotor->isMotorConected(),
        m_smallYawMotor->isMotorConected(),
        m_pitchMotor->isMotorConected(),
        m_frictionLeftMotor->isMotorConected(),
        m_frictionRightMotor->isMotorConected(),
        m_rammerMotor->isMotorConected(),
        m_remoteControl.isConnected(),
        isControlMsgOnline};

    static constexpr TuneHz kMotorNotes[] = {
        // TuneHz::E5,
        // TuneHz::D5,
        // TuneHz::C5,
        // TuneHz::D5,
        // TuneHz::E5,
        // TuneHz::F5, 
        // TuneHz::E5, 
        // TuneHz::D5, 
        // TuneHz::F6};

        TuneHz::C5,
        TuneHz::D5,
        TuneHz::E5,
        TuneHz::F5,
        TuneHz::G5,
        TuneHz::A5, 
        TuneHz::B5, 
        TuneHz::C6};

    static_assert(sizeof(monitoredStatus) / sizeof(monitoredStatus[0]) ==
                      sizeof(kMotorNotes) / sizeof(kMotorNotes[0]),
                  "motor status tone table size mismatch");

    static TuneItem sStatusTuneItems[] = {
        {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::C5, true},
        {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::D5, true},
        {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::E5, true},
        {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::F5, true},
        {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::G5, true},
        {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::A5, true},
        {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::B5, true},
        {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::C6, true},
        {static_cast<uint16_t>(MOTOR_STATUS_PAUSE_MS), TuneHz::REST, true}};
        // {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::E5, true},
        // {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::D5, true},
        // {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::C5, true},
        // {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::D5, true},
        // {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::E5, true},
        // {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::F5, true},
        // {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::E5, true},
        // {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::D5, true},
        // {static_cast<uint16_t>(MOTOR_STATUS_SLOT_MS), TuneHz::E5, true},
        // {static_cast<uint16_t>(MOTOR_STATUS_PAUSE_MS), TuneHz::REST, true}};

        
    static TuneList sStatusTuneList(sStatusTuneItems, true);
    static bool sTuneListLoaded = false;

    if (!sTuneListLoaded) {
        m_buzzer->loadTuneList(&sStatusTuneList);
        sTuneListLoaded = true;
    }

    for (uint32_t i = 0U; i < static_cast<uint32_t>(sizeof(monitoredStatus) / sizeof(monitoredStatus[0])); ++i) {
        sStatusTuneItems[i].muted = !monitoredStatus[i];
    }
    sStatusTuneItems[sizeof(sStatusTuneItems) / sizeof(sStatusTuneItems[0]) - 1U].muted = true;

    m_buzzer->playSchedule();
}

void Gimbal::modeSelect()
{
    // 更新遥控器状态
    m_remoteControl.updateEvent();
    // 没连遥控器就无力
    if (!m_remoteControl.isConnected()) {
        m_gimbalMode         = GIMBAL_NO_FORCE;
        m_chassisMode        = CHASSIS_NO_FORCE;
        m_autoControlVariant = AUTO_VARIANT_NORMAL;
        m_frictionState = false;
        return;
    }
    // 根据右拨杆选择云台模式
    switch (m_remoteControl.getRightSwitchStatus()) {
        case DR16RemoteControl::SwitchStatus3Pos::SWITCH_DOWN:
            m_gimbalMode  = GIMBAL_NO_FORCE;
            m_chassisMode = CHASSIS_NO_FORCE;
            break;
        case DR16RemoteControl::SwitchStatus3Pos::SWITCH_MIDDLE:
            m_gimbalMode  = MANUAL_CONTROL;
            m_chassisMode = FOLLOW_GIMBAL;
            break;
        case DR16RemoteControl::SwitchStatus3Pos::SWITCH_UP:
            m_gimbalMode  = AUTO_CONTROL;
            m_chassisMode = NAVI_CONTROL;
            break;
        default:
            m_gimbalMode  = GIMBAL_NO_FORCE;
            m_chassisMode = CHASSIS_NO_FORCE;
            break;
    }

    if (m_gimbalMode == AUTO_CONTROL && m_command != nullptr) {
        m_autoControlVariant =
            m_command->getHillyMode() ? AUTO_VARIANT_HILLY : AUTO_VARIANT_NORMAL;
        if (m_autoControlVariant == AUTO_VARIANT_HILLY) {
            m_chassisMode = HILLY_FOLLOW_BIG_YAW;
        }
    } else {
        m_autoControlVariant = AUTO_VARIANT_NORMAL;
    }

    dbg_gimbalMode = static_cast<uint8_t>(m_gimbalMode);
}


/******************************************************************************
 *                            云台控制
 ******************************************************************************/
// 云台YAW轴控制
void Gimbal::yawControl()
{
    switch (m_gimbalMode) {
        case GIMBAL_NO_FORCE:
            m_smallYawMotor->openloopControl(0);
            m_bigYawMotor->openloopControl(0);
            break;

        case CALIBRATION:
            m_smallYawMotor->openloopControl(0);
            m_bigYawMotor->openloopControl(0);
            break;

        case MANUAL_CONTROL: {       
            calculateAllAnglesData();
            setExternalPIDMessageToYawMotors();
        } break;
        
        case AUTO_CONTROL: {
            if (m_autoControlVariant == AUTO_VARIANT_HILLY) {
                m_targetYawAngle = m_command->getTargetGimbalAbsYawAngle();
                calculateAllAnglesDataWithDeadSmallYawAndControlBigYawDirectly();
                setExternalPIDMessageToYawMotorsWithDeadSmallYawAndControlBigYawDirectly();
                m_command->unsetFound(); // unset the found flag in case of other logic's decision
            } else if (m_command->getFound()) {
                // if autoaim found, then use autoaim mode
                // 视觉帧率下目标为阶跃量，先低通再进外环，避免外环Kd把台阶放大成高频抖动
                m_targetYawAngle =
                    filterAutoYawTarget(m_command->getTargetGimbalAbsYawAngle() + M_PI);
                calculateAllAnglesData();
                setExternalPIDMessageToYawMotors();
            } else {
                // else maintain the normal gimbal behavior
                calculateAllAnglesData();
                setExternalPIDMessageToYawMotors();
            }
            break;
        }
        default:
            break;
    }
}


// 云台Pitch控制
void Gimbal::pitchControl()
{
    switch (m_gimbalMode) {
        case GIMBAL_NO_FORCE:
            m_pitchMotor->openloopControl(0.0f);
            break;

        case CALIBRATION:
            m_pitchMotor->openloopControl(0.0f);
            break;

        case MANUAL_CONTROL: {
            setPitchExternalPIDMessageToPitchMotor();
            break;
        }
        case AUTO_CONTROL: {
            if (m_autoControlVariant == AUTO_VARIANT_NORMAL && m_command->getFound()) {
                m_targetPitchAngle = -m_command->getTargetGimbalAbsPitchAngle();
                setPitchExternalPIDMessageToPitchMotor();
                break;
            } else {
                setPitchExternalPIDMessageToPitchMotor();
            }
        }
        default:
            break;
    }
}

fp32 tem_velocity = 0.0f;
fp32 tem_imu      = 0.0f;

// 视觉yaw目标一阶低通：按最短路径插值，跨越±PI时不会反向绕行
fp32 Gimbal::filterAutoYawTarget(const fp32 target)
{
    const fp32 normalizedTarget = GSRLMath::normalizeDeltaAngle(target);
    if (!m_autoYawTargetFilterInited) {
        m_autoYawTargetFiltered     = normalizedTarget;
        m_autoYawTargetFilterInited = true;
        return m_autoYawTargetFiltered;
    }
    const fp32 delta =
        GSRLMath::normalizeDeltaAngle(normalizedTarget - m_autoYawTargetFiltered);
    m_autoYawTargetFiltered =
        GSRLMath::normalizeDeltaAngle(m_autoYawTargetFiltered + AUTO_TARGET_LPF_ALPHA * delta);
    return m_autoYawTargetFiltered;
}

// 云台Yaw外部反馈值闭环控制
void Gimbal::setExternalPIDMessageToYawMotors()
{
    const fp32 gyro_z                     = imu->getGyro().z;
    const fp32 velocityBetweenSmallAndBig = m_smallYawMotor->getCurrentAngularVelocity();
    tem_velocity                          = velocityBetweenSmallAndBig;
    tem_imu                               = gyro_z;
    const fp32 bigYawRealVelocity         = gyro_z + velocityBetweenSmallAndBig;

    fp32 temBigYawLimtedError = 0; 
    temBigYawLimtedError = GSRLMath::normalizeDeltaAngle(m_bigYawRealAngle - m_bigYawControlTargetAngle);
    if (temBigYawLimtedError > BIG_YAW_LIMTED_ERROR)
    {
        temBigYawLimtedError = BIG_YAW_LIMTED_ERROR;
    }
    else if (temBigYawLimtedError < -BIG_YAW_LIMTED_ERROR)
    {
        temBigYawLimtedError = -BIG_YAW_LIMTED_ERROR;
    }
    fp32 bigYawfdbData[2] = {temBigYawLimtedError, -bigYawRealVelocity};
    fp32 smallYawfdbData[2] = {GSRLMath::normalizeDeltaAngle(m_smallYawMotorEncoderAngle - m_smallYawControlTargetAngle), -(imu->getGyro().z)};

    m_bigYawMotor->externalClosedloopControl(0.0f, bigYawfdbData, 2);
    m_smallYawMotor->externalClosedloopControl(0.0f, smallYawfdbData, 2);
    m_smallYawMotorErrorAngle = GSRLMath::normalizeDeltaAngle(m_smallYawRealAngle - m_smallYawControlTargetAngle);
}

//过起伏路段时的大yaw和小yaw锁死时的云台Yaw外部反馈值闭环控制
void Gimbal::setExternalPIDMessageToYawMotorsWithDeadSmallYawAndControlBigYawDirectly()
{
    // Dead模式下外环KD临时置0，避免编码器差分噪声导致高频抖动
    if (m_smallYawPID) {
        auto outerParam = m_smallYawPID->getOuterLoop().pidGetParam();
        outerParam.Kd   = SMALL_YAW_OUTER_KD_DEAD;
        m_smallYawPID->getOuterLoop().pidSetParam(outerParam);
    }

    const fp32 gyro_z                     = imu->getGyro().z;
    const fp32 velocityBetweenSmallAndBig = m_smallYawMotor->getCurrentAngularVelocity();
    const fp32 bigYawRealVelocity         = gyro_z + velocityBetweenSmallAndBig;
    fp32 bigYawfdbData[2] = {
        GSRLMath::normalizeDeltaAngle(m_bigYawRealAngle - m_bigYawControlTargetAngle),
        -bigYawRealVelocity};
    fp32 smallYawfdbData[2] = {GSRLMath::normalizeDeltaAngle(m_smallYawMotorEncoderAngle - m_smallYawControlTargetAngle), velocityBetweenSmallAndBig};
    m_bigYawMotor->externalClosedloopControl(0.0f, bigYawfdbData, 2);
    m_smallYawMotor->externalClosedloopControl(0.0f, smallYawfdbData, 2);

    // 恢复外环KD，确保切回普通模式时参数正确
    if (m_smallYawPID) {
        auto outerParam = m_smallYawPID->getOuterLoop().pidGetParam();
        outerParam.Kd   = SMALL_YAW_OUTER_KD;
        m_smallYawPID->getOuterLoop().pidSetParam(outerParam);
    }
}

// 云台Pitch外部反馈值闭环控制
void Gimbal::setPitchExternalPIDMessageToPitchMotor()
{
    if (m_targetPitchAngle > PITCH_UPPER_LIMIT) {
        m_targetPitchAngle = PITCH_UPPER_LIMIT;
    } else if (m_targetPitchAngle < PITCH_LOWER_LIMIT) {
        m_targetPitchAngle = PITCH_LOWER_LIMIT;
    }
    m_pitchRealAngle     = imu->getEulerAngle().y;
    fp32 pitchFdbData[2] = {GSRLMath::normalizeDeltaAngle(-m_pitchRealAngle + m_targetPitchAngle), imu->getGyro().y};
    m_pitchMotor->externalClosedloopControl(0.0f, pitchFdbData, 2);
}

/******************************************************************************
 *                            底盘控制
 ******************************************************************************/
void Gimbal::chassisControl()
{
    switch (m_chassisMode) {
        case CHASSIS_NO_FORCE:
            m_chassisTargetSpeed = 0.0f;
            break;

        case NO_FOLLOW:
            convertGimbalTargetSpeedToChassisTargetSpeed();
            break;

        case FOLLOW_GIMBAL: {
            // 使用PID控制器计算底盘旋转速度
            // 反馈值：底盘相对于大Yaw的角度偏差（归一化到[-π, π]）
            fp32 angleFeedback = GSRLMath::normalizeDeltaAngle(m_bigYawMotorEncoderAngle + CHASSIS_FOLLOW_ANGLE_OFFSET_RAD);

            // 迟滞死区：进入阈值=DEADZONE，退出阈值=DEADZONE+HYSTERESIS
            const fp32 absAngle = fabsf(angleFeedback);
            if (m_isInChassisDeadzone) {
                if (absAngle > CHASSIS_FOLLOW_DEADZONE_RAD + CHASSIS_FOLLOW_HYSTERESIS_RAD) {
                    m_isInChassisDeadzone = false;
                }
            } else {
                if (absAngle < CHASSIS_FOLLOW_DEADZONE_RAD) {
                    m_isInChassisDeadzone = true;
                }
            }
            // 死区内输出为0，死区外原值送入PID
            if (m_isInChassisDeadzone) {
                angleFeedback = 0.0f;
            }
            // 目标：角度偏差为0，即底盘与云台对齐
            m_gimbalTargetSpeed.z = m_chassisFollowPID.controllerCalculate(0.0f, &angleFeedback, 1);
            // x/y 由 getTargetAngleFromRemoteControl() 从遥控器左摇杆写入，这里不动
            convertGimbalTargetSpeedToChassisTargetSpeed();
            break;
        }

        case HILLY_FOLLOW_BIG_YAW: {
            // 旋转沿用底盘跟随大Yaw的PID（小Yaw锁死，底盘转动配合大Yaw指向）aa
            fp32 angleFeedback = GSRLMath::normalizeDeltaAngle(m_bigYawMotorEncoderAngle + CHASSIS_FOLLOW_ANGLE_OFFSET_RAD);

            const fp32 absAngle = fabsf(angleFeedback);
            if (m_isInChassisDeadzone) {
                if (absAngle > CHASSIS_FOLLOW_DEADZONE_RAD + CHASSIS_FOLLOW_HYSTERESIS_RAD) {
                    m_isInChassisDeadzone = false;
                }
            } else {
                if (absAngle < CHASSIS_FOLLOW_DEADZONE_RAD) {
                    m_isInChassisDeadzone = true;
                }
            }
            if (m_isInChassisDeadzone) {
                angleFeedback = 0.0f;
            }
            m_gimbalTargetSpeed.z = m_chassisFollowPID.controllerCalculate(0.0f, &angleFeedback, 1);

            // x/y 取自上位机 twist，并加 200ms 看门狗：链路失联立刻归零
            if (!m_command->isFresh()) {
                m_gimbalTargetSpeed.x = 0.0f;
                m_gimbalTargetSpeed.y = 0.0f;
            } else {
                const float *linear   = m_command->getTargetChasisTwistLinear();
                m_gimbalTargetSpeed.x = linear[0];
                m_gimbalTargetSpeed.y = linear[1];
            }
            convertGimbalTargetSpeedToChassisTargetSpeed();
            break;
        }

        case SPINNING:
            m_gimbalTargetSpeed.z = CHASSIS_SPINNING_VELOCITY;
            convertGimbalTargetSpeedToChassisTargetSpeed();
            break;

        case SPINNING_TWO:
            m_gimbalTargetSpeed.z = -CHASSIS_SPINNING_VELOCITY;
            convertGimbalTargetSpeedToChassisTargetSpeed();
            break;

        case NAVI_CONTROL: {
            // 大于200ms没更新就弃用
            if (!m_command->isFresh()) {
                m_gimbalTargetSpeed.x = 0.0f;
                m_gimbalTargetSpeed.y = 0.0f;
                m_gimbalTargetSpeed.z = 0.0f;
                convertGimbalTargetSpeedToChassisTargetSpeed();
                break;
            }
            // 上位机导航控制：x/y/z 全部来自上位机 twist
            const float *linear   = m_command->getTargetChasisTwistLinear();
            const float *angular  = m_command->getTargetChasisTwistAngular();
            m_gimbalTargetSpeed.x = linear[0];
            m_gimbalTargetSpeed.y = linear[1];
            m_gimbalTargetSpeed.z = angular[2];
            // if ((g_referee.gameProgress == 4) || (g_referee.gameProgress == 3))
            // {

            //     m_gimbalTargetSpeed.z = 1.0f;
            // }
            // else{
            //     m_gimbalTargetSpeed.z = 0.0f;
            // }
            convertGimbalTargetSpeedToChassisTargetSpeed();
            break;
        }

        default:
            break;
    }
}

inline void Gimbal::convertGimbalTargetSpeedToChassisTargetSpeed()
{
    using Matrix33f = GSRLMath::Matrix33f;
    // 使用大Yaw编码器角度进行坐标变换（底盘跟随大Yaw）
    fp32 deltaAngle = GSRLMath::normalizeDeltaAngle(m_bigYawMotorEncoderAngle);
    Matrix33f transCoordinateMatrix(Matrix33f::ROTATION, -deltaAngle, {0.0f, 0.0f, 1.0f});
    m_chassisTargetSpeed = transCoordinateMatrix * m_gimbalTargetSpeed;
    fp32 Max             = std::max(fabsf(m_chassisTargetSpeed.x), fabsf(m_chassisTargetSpeed.y));
    if (Max > 1.0f) {
        m_chassisTargetSpeed.x /= Max;
        m_chassisTargetSpeed.y /= Max;
    }
    if (m_chassisTargetSpeed.z > 1.0f) {
        m_chassisTargetSpeed.z = 1.0f;
    } else if (m_chassisTargetSpeed.z < -1.0f) {
        m_chassisTargetSpeed.z = -1.0f;
    }
}

/******************************************************************************
 *                            角度获取及换算
 ******************************************************************************/

void Gimbal::calculateAllAnglesData()
{
    getSmallYawMotorEncoderAngle();
    getBigYawMotorEncoderAngle();
    calculateSmallYawRealAngle();
    calculateBigYawRealAngle();
    calculateContoledAnglesData();
}

void Gimbal::calculateAllAnglesDataWithDeadSmallYawAndControlBigYawDirectly()
{
    getSmallYawMotorEncoderAngle();
    getBigYawMotorEncoderAngle();
    calculateSmallYawRealAngle();
    calculateBigYawRealAngle();
    calculateControledAnglesDataWithDeadSmallYawAndControlBigYawDirectly();
}

void Gimbal::getSmallYawMotorEncoderAngle()
{
    m_smallYawMotorEncoderAngle = m_smallYawMotor->getCurrentAngle();
}

void Gimbal::getBigYawMotorEncoderAngle()
{
    m_bigYawMotorEncoderAngle = m_bigYawMotor->getCurrentAngle();
}

void Gimbal::calculateSmallYawRealAngle()
{
    m_smallYawRealAngle = GSRLMath::normalizeDeltaAngle(m_originSmallYawAngle);
}

void Gimbal::calculateBigYawRealAngle()
{
    m_differenceValueBetweenSmallAndBigYaw =
        GSRLMath::normalizeDeltaAngle(SMALL_YAW_ZERO_RAD - m_smallYawMotorEncoderAngle);

    m_bigYawRealAngle =
        GSRLMath::normalizeDeltaAngle(m_smallYawRealAngle + m_differenceValueBetweenSmallAndBigYaw);
}

void Gimbal::calculateContoledAnglesData()
{
    const fp32 kRelHalfLimit  = 1.0471975512f;        // pi/3 = 60deg
    const fp32 kRelMargin     = 0.0872664626f / 4.0f; // 5deg
    const fp32 kRelSoftLimit  = kRelHalfLimit - kRelMargin;
    const fp32 kBigFollowGain = 0.10f;

    auto angDiff = [&](fp32 a, fp32 b) -> fp32 {
        return GSRLMath::normalizeDeltaAngle(a - b);
    };
    auto absf = [](fp32 x) -> fp32 { return (x >= 0.0f) ? x : -x; };

    m_targetYawAngle    = GSRLMath::normalizeDeltaAngle(m_targetYawAngle);
    m_smallYawRealAngle = GSRLMath::normalizeDeltaAngle(m_smallYawRealAngle);
    m_bigYawRealAngle   = GSRLMath::normalizeDeltaAngle(m_bigYawRealAngle);

    fp32 small_target_global = m_targetYawAngle;

    if (!m_bigYawSmoothedTargetInited) {
        m_bigYawSmoothedTarget       = m_bigYawRealAngle;
        m_bigYawSmoothedTargetInited = true;
    }

    // 计算小YAW需要偏转的量（目标相对于大YAW当前角度）
    fp32 rel_need = angDiff(small_target_global, m_bigYawRealAngle);

    // 在独立控制区内：大YAW冻结，只动小YAW
    // 超出范围：大YAW跟随，目标是让小YAW偏转量收敛到区域边界
    if (absf(rel_need) <= SMALL_YAW_ZONE_HALF_RAD) {
        m_bigYawSmoothedTarget = m_bigYawRealAngle;
    } else {
        fp32 sgn             = (rel_need >= 0.0f) ? 1.0f : -1.0f;
        fp32 bigYawDesired   = GSRLMath::normalizeDeltaAngle(small_target_global - sgn * SMALL_YAW_ZONE_HALF_RAD);
        fp32 e_big           = angDiff(bigYawDesired, m_bigYawSmoothedTarget);
        m_bigYawSmoothedTarget = GSRLMath::normalizeDeltaAngle(m_bigYawSmoothedTarget + kBigFollowGain * e_big);
    }

    // 软限位：实测偏差超限时强制修正大YAW目标
    fp32 rel_meas = angDiff(m_smallYawRealAngle, m_bigYawRealAngle);
    if (absf(rel_meas) > kRelSoftLimit) {
        fp32 sgn               = (rel_meas >= 0.0f) ? 1.0f : -1.0f;
        m_bigYawSmoothedTarget = GSRLMath::normalizeDeltaAngle(m_smallYawRealAngle - sgn * kRelSoftLimit);
    }

    // 小YAW电机目标，限幅在软限位内
    if (absf(rel_need) > kRelSoftLimit) {
        fp32 sgn = (rel_need >= 0.0f) ? 1.0f : -1.0f;
        rel_need = sgn * kRelSoftLimit;
    }

    fp32 small_motor_target =
        GSRLMath::normalizeDeltaAngle(SMALL_YAW_ZERO_RAD + rel_need);

    setBigYawTargetAngle(m_bigYawSmoothedTarget);
    setSmallYawTargetAngle(small_motor_target);
}

void Gimbal::calculateControledAnglesDataWithDeadSmallYawAndControlBigYawDirectly()
{
    m_targetYawAngle  = GSRLMath::normalizeDeltaAngle(m_targetYawAngle);
    m_bigYawRealAngle = GSRLMath::normalizeDeltaAngle(m_bigYawRealAngle);

    m_bigYawSmoothedTarget       = m_bigYawRealAngle;
    m_bigYawSmoothedTargetInited = true;

    setBigYawTargetAngle(m_targetYawAngle);
    setSmallYawTargetAngle(SMALL_YAW_ZERO_RAD);
}

void Gimbal::setSmallYawTargetAngle(const fp32 targetAngle)
{
    m_smallYawControlTargetAngle = targetAngle;
}

void Gimbal::setBigYawTargetAngle(const fp32 targetAngle)
{
    m_bigYawControlTargetAngle = targetAngle;
}

void Gimbal::imuGetYawAngleLoop()
{
    imu->solveAttitude();
    getIMUAttitude();
}

void Gimbal::getIMUAttitude()
{
    m_originSmallYawAngle = GSRLMath::normalizeDeltaAngle(imu->getEulerAngle().z);
}

void Gimbal::calculateChassisAcceleration()
{
    if (!DWT_IsInit()) {
        m_chassisAcceleration = 0.0f;
        return;
    }

    static uint32_t lastTick          = DWT_GetTimestamp();
    static fp32     lastChassisSpeedX = 0.0f;

    fp32 dt_s = DWT_GetDeltaTime(&lastTick);
    if (dt_s <= 0.0f) {
        m_chassisAcceleration = 0.0f;
        return;
    }

    m_chassisAcceleration = (m_gimbalTargetSpeed.x - lastChassisSpeedX) / dt_s;
    lastChassisSpeedX     = m_gimbalTargetSpeed.x;
}


/******************************************************************************
 *                            遥控器相关
 ******************************************************************************/
void Gimbal::getTargetAngleFromRemoteControl()
{
    // AUTO_CONTROL模式下云台角度由上位机控制，不叠加遥控器输入
    if ((m_gimbalMode != AUTO_CONTROL) || (!m_remoteControl.isConnected())) {
        m_targetYawAngle += -m_remoteControl.getRightStickX() * DT7_STICK_YAW_SENSITIVITY;
        m_targetYawAngle = GSRLMath::normalizeDeltaAngle(m_targetYawAngle);
        m_targetPitchAngle += m_remoteControl.getRightStickY() * DT7_STICK_PITCH_SENSITIVITY;
        m_targetPitchAngle = GSRLMath::normalizeDeltaAngle(m_targetPitchAngle);
        if (m_targetPitchAngle > PITCH_UPPER_LIMIT) {
            m_targetPitchAngle = PITCH_UPPER_LIMIT;
        } else if (m_targetPitchAngle < PITCH_LOWER_LIMIT) {
            m_targetPitchAngle = PITCH_LOWER_LIMIT;
        }
    }

    switch (m_chassisMode) {
        case CHASSIS_NO_FORCE:
            m_gimbalTargetSpeed = 0.0f;
            break;
        case NO_FOLLOW:
        case FOLLOW_GIMBAL:
        case SPINNING:
        case SPINNING_TWO:
            m_gimbalTargetSpeed.y = m_remoteControl.getLeftStickY() * (DT7_CHASSIS_SPEED_SENSITIVITY);
            m_gimbalTargetSpeed.x = m_remoteControl.getLeftStickX() * (-DT7_CHASSIS_SPEED_SENSITIVITY);
            break;
        case NAVI_CONTROL:
        case HILLY_FOLLOW_BIG_YAW:
            // NAVI_CONTROL模式下底盘速度由上位机控制，不使用遥控器输入
            break;
        default:
            break;
    }
}

/******************************************************************************
 *                            数据传输
 ******************************************************************************/
// ===== 大 yaw TX 侧诊断（2026-05-08 王） =====
// 用 LiveWatch 看；定位完后整组可删
volatile uint32_t dbg_lk141_tx_attempt   = 0;   // 调用 HAL_CAN_AddTxMessage 的次数
volatile uint32_t dbg_lk141_tx_ok        = 0;   // 返回 HAL_OK 的次数
volatile uint32_t dbg_lk141_tx_fail      = 0;   // 非 HAL_OK 的次数
volatile uint16_t dbg_lk141_tx_stdid     = 0;   // 实际写入 header 的 StdId（应当 0x141）
volatile uint8_t  dbg_lk141_tx_data0     = 0;   // 最近一次 TX 的 data[0]，看是 0x8C 还是 0xA1

void Gimbal::transmitMotorControlData()
{
    static uint8_t txCycle = 0;
    uint32_t txMailbox = 0;

    if (txCycle == 0) {
        // 周期1：发送大小云台电机控制数据
        HAL_CAN_AddTxMessage(&hcan1,
                             m_smallYawMotor->getMotorControlHeader(),
                             m_smallYawMotor->getMotorControlData(),
                             &txMailbox);

        const CAN_TxHeaderTypeDef *hdr = m_bigYawMotor->getMotorControlHeader();
        const uint8_t             *dat = m_bigYawMotor->getMotorControlData();
        dbg_lk141_tx_stdid = (uint16_t)hdr->StdId;
        dbg_lk141_tx_data0 = dat[0];
        dbg_lk141_tx_attempt++;
        if (HAL_CAN_AddTxMessage(&hcan1, hdr, dat, &txMailbox) == HAL_OK) {
            dbg_lk141_tx_ok++;
        } else {
            dbg_lk141_tx_fail++;
        }
    } else {
        // 周期2：发送Pitch和摩擦轮+拨弹轮电机控制数据
        HAL_CAN_AddTxMessage(&hcan1,
                             m_pitchMotor->getMotorControlHeader(),
                             m_pitchMotor->getMotorControlData(),
                             &txMailbox);
        {
            static uint8_t shootBuf[8];
            const uint8_t *d1 = m_frictionRightMotor->getMotorControlData();
            const uint8_t *d2 = m_frictionLeftMotor->getMotorControlData();
            const uint8_t *d3 = m_rammerMotor->getMotorControlData();
            for (int i = 0; i < 8; i++) shootBuf[i] = d1[i] | d2[i] | d3[i];
            HAL_CAN_AddTxMessage(&hcan1, m_frictionRightMotor->getMotorControlHeader(), shootBuf, &txMailbox);
        }
    }

    txCycle ^= 1;
}

void Gimbal::receiveRemoteControlDataFromISR(const uint8_t *rxData, uint16_t length)
{
    m_remoteControl.receiveRxDataFromISR(rxData, length);
}

void Gimbal::receiveGimbalMotorDataFromISR(const can_rx_message_t *rxMessage)
{
    if (m_smallYawMotor->decodeCanRxMessageFromISR(rxMessage)) return;
    if (m_bigYawMotor->decodeCanRxMessageFromISR(rxMessage)) return;
    if (m_pitchMotor->decodeCanRxMessageFromISR(rxMessage)) return;
    if (m_frictionRightMotor->decodeCanRxMessageFromISR(rxMessage)) return;
    if (m_frictionLeftMotor->decodeCanRxMessageFromISR(rxMessage)) return;
    if (m_rammerMotor->decodeCanRxMessageFromISR(rxMessage)) return;
}


//我上C接收底盘数据的函数
void Gimbal::receiveChassisDataFromISR(const can_rx_message_t *rxMessage)
{
    if (rxMessage->header.StdId == CHASSIS_TO_GIMBAL_CAN_ID && rxMessage->header.DLC == 7) {
        g_referee.gameProgress    = rxMessage->data[0];
        g_referee.stageRemainTime = rxMessage->data[1] | (static_cast<uint16_t>(rxMessage->data[2]) << 8);
        g_referee.currentHP       = rxMessage->data[3] | (static_cast<uint16_t>(rxMessage->data[4]) << 8);
        g_referee.availableHeat   = rxMessage->data[5] | (static_cast<uint16_t>(rxMessage->data[6]) << 8);
    } else if (rxMessage->header.StdId == CHASSIS_TO_GIMBAL_SHOOT_CAN_ID && rxMessage->header.DLC == 8) {
        // 弹丸初速度抢发：bytes[0..3]=float initial_speed, byte[4]=shooter_number, byte[5]=shoot_seq
        float speed = 0.0f;
        std::memcpy(&speed, &rxMessage->data[0], sizeof(float));
        g_referee.bulletInitialSpeed  = speed;
        g_referee.bulletShooterNumber = rxMessage->data[4];
        g_referee.bulletShootSeq      = rxMessage->data[5];
    } else if (rxMessage->header.StdId == CHASSIS_TO_GIMBAL_EVENT_CAN_ID && rxMessage->header.DLC == 7) {
        g_referee.allowedBulletAmount = rxMessage->data[0] | (static_cast<uint16_t>(rxMessage->data[1]) << 8);
        g_referee.shootOutput         = rxMessage->data[2];
        g_referee.eventData           = rxMessage->data[3]                          
                              | (static_cast<uint32_t>(rxMessage->data[4]) << 8)    
                              | (static_cast<uint32_t>(rxMessage->data[5]) << 16)   
                              | (static_cast<uint32_t>(rxMessage->data[6]) << 24);  
        const uint32_t event = g_referee.eventData;
        g_referee.isOwnRechargeAreaOccupied    = static_cast<bool>((event >> 0)  & 0x1U);
        g_referee.stateOfOwnSmallEnergyMachine = static_cast<uint8_t>((event >> 3)  & 0x3U);
        g_referee.stateOfOwnBigEnergyMachine   = static_cast<uint8_t>((event >> 5)  & 0x3U);
        g_referee.ownCentralHighlandStatus     = static_cast<uint8_t>((event >> 7)  & 0x3U);
        g_referee.ownTrapezoidHighlandStatus   = static_cast<uint8_t>((event >> 9)  & 0x3U);
        g_referee.enemyDartLastHitTime       = static_cast<uint16_t>((event >> 11) & 0x1FFU);
        g_referee.enemyDartLastHitTarget     = static_cast<uint8_t>((event >> 20) & 0x7U);
        g_referee.centerBuffZoneStatus       = static_cast<uint8_t>((event >> 23) & 0x3U);
        g_referee.ownFortressBuffZoneStatus  = static_cast<uint8_t>((event >> 25) & 0x3U);
        g_referee.ownOutpostBuffZoneStatus   = static_cast<uint8_t>((event >> 27) & 0x3U);
        g_referee.isOwnBaseBuffZoneOccupied  = static_cast<bool>((event >> 29) & 0x1U);
    }

}

//我上C向底盘发送数据的函数
void Gimbal::transmitChassisControlData()
{
    CAN_TxHeaderTypeDef header;
    uint8_t txData[8];
    uint16_t tempX, tempY, tempZ;
    header.DLC   = 8;
    header.IDE   = CAN_ID_STD;
    header.RTR   = CAN_RTR_DATA;
    header.StdId = GIMBAL_TO_CHASSIS_CAN_ID;
    tempX        = GSRLMath::convertFloatToUint(m_chassisTargetSpeed.x, -1.0f, 1.0f, 16);
    tempY        = GSRLMath::convertFloatToUint(m_chassisTargetSpeed.y, -1.0f, 1.0f, 16);
    tempZ        = GSRLMath::convertFloatToUint(-m_chassisTargetSpeed.z, -1.0f, 1.0f, 16);
    txData[0]    = (tempX >> 8);
    txData[1]    = tempX;
    txData[2]    = (tempY >> 8);
    txData[3]    = tempY;
    txData[4]    = (tempZ >> 8);
    txData[5]    = tempZ;
    txData[6]    = g_referee.currentHP < 200 ? 1 : 0;      // 当前血量大于0则发送1，否则发送0
    txData[7]    = g_referee.stageRemainTime > 10 ? 1 : 0; // 阶段剩余时间大于10s则发送1，否则发送0
    uint32_t txMailbox;
    HAL_CAN_AddTxMessage(&hcan2, &header, txData, &txMailbox);

    CAN_TxHeaderTypeDef header2;
    uint8_t txData2[2];
    header2.DLC   = 2;
    header2.IDE   = CAN_ID_STD;
    header2.RTR   = CAN_RTR_DATA;
    header2.StdId = GIMBAL_TO_CHASSIS_CAN_ID_TWO;
    bool noforce;
    if (m_gimbalMode == GIMBAL_NO_FORCE)
    {
        noforce = true;
    }
    else{
        noforce = false;
    }
    txData2[0]    = uint8_t(noforce);
    txData2[1]    = (m_command != nullptr) ? uint8_t(m_command->getStrategyMode()) : 0;
    HAL_CAN_AddTxMessage(&hcan2, &header2, txData2, &txMailbox);

}

/******************************************************************************
 *                            发射系统实现
 ******************************************************************************/
void Gimbal::shootPlan()
{
    switch (m_gimbalMode) {
        case GIMBAL_NO_FORCE:
            m_frictionState        = false;
            m_isFiring = false;
            break;
        
        case MANUAL_CONTROL:
            // 左拨杆中→上跳变：切换摩擦轮状态（STOP ↔ FIRING）
            if (m_remoteControl.getLeftSwitchEvent() == DR16RemoteControl::SwitchEvent3Pos::SWITCH_TOGGLE_MIDDLE_UP) {
                m_frictionState = !m_frictionState;
            }

            if (m_frictionState == true){
                if (m_remoteControl.getLeftSwitchStatus() == DR16RemoteControl::SwitchStatus3Pos::SWITCH_DOWN){
                    m_isFiring = true;                                                          
                }
                else if(m_remoteControl.getLeftSwitchStatus() == DR16RemoteControl::SwitchStatus3Pos::SWITCH_MIDDLE){
                    m_isFiring = false;
                }
                else{
                    m_isFiring = false;
                }
            }
            if (m_frictionState == false){
                m_isFiring = false;
            }
            break;
        case AUTO_CONTROL:
        if (m_remoteControl.getLeftSwitchEvent() == DR16RemoteControl::SwitchEvent3Pos::SWITCH_TOGGLE_MIDDLE_UP) {
                m_frictionState = !m_frictionState;
            }
        {
            const bool heatAllowsFiring =
                m_isFiring
                    ? (g_referee.availableHeat > AUTO_SHOOT_HEAT_OFF_THRESHOLD)
                    : (g_referee.availableHeat >= AUTO_SHOOT_HEAT_ON_THRESHOLD);
            if (m_frictionState == true && m_command->getShootOrNot() && heatAllowsFiring) {
                m_isFiring = true;
            } else {
                m_isFiring = false;
            }
        }
            break;
        default:
            break;
    }
}


void Gimbal::shootControl()
{
    
    if (m_frictionState) {
        m_frictionLeftMotor->angularVelocityClosedloopControl(FRICTION_TARGET_ANGULAR_VELOCITY);
        m_frictionRightMotor->angularVelocityClosedloopControl(-FRICTION_TARGET_ANGULAR_VELOCITY);
    } else { 
        m_frictionLeftMotor->angularVelocityClosedloopControl(0.0f);
        m_frictionRightMotor->angularVelocityClosedloopControl(0.0f);
        m_rammerMotor->openloopControl(0.0f);
    }
    if (m_gimbalMode == GIMBAL_NO_FORCE)
    {
        m_frictionLeftMotor->openloopControl(0.0f);
        m_frictionRightMotor->openloopControl(0.0f);
    }
    if (m_frictionState){
    if (m_isFiring == true)
    {
        m_rammerMotor->angularVelocityClosedloopControl(RAMMER_TARGET_ANGULAR_VELOCITY);
    }
    else
    {
        m_rammerMotor->angularVelocityClosedloopControl(0);
    }
    }
}

/******************************************************************************
 *                            调试区
 ******************************************************************************/

void Gimbal::vofaSendingLoop()
{
    m_vofa->writeData(m_smallYawRealAngle);
    m_vofa->writeData(m_targetYawAngle);
    m_vofa->writeData(m_smallYawRealAngle - m_targetYawAngle);
    m_vofa->sendFrame();
}

void Gimbal::testForFollowingError()
{
    if (isUsingDebugging == true && m_remoteControl.isConnected() && m_remoteControl.getRightSwitchStatus() == DR16RemoteControl::SwitchStatus3Pos::SWITCH_MIDDLE){
        constexpr fp32 TEST_DT = 0.001f;

        m_howLongDidIFuckingMove += TEST_DT;
        m_peakValue = 30.0f * MATH_PI / 180.0f;

        int freqIndex = 0;

        if (m_howLongDidIFuckingMove < 10.0f) {
            m_frequency = 0.5f;
            freqIndex = 0;
        } else if (m_howLongDidIFuckingMove < 20.0f) {
            m_frequency = 0.6f;
            freqIndex = 1;
        } else if (m_howLongDidIFuckingMove < 30.0f) {
            m_frequency = 0.7f;
            freqIndex = 2;
        } else if (m_howLongDidIFuckingMove < 40.0f) {
            m_frequency = 0.8f;
            freqIndex = 3;
        } else if (m_howLongDidIFuckingMove < 50.0f) {
            m_frequency = 0.9f;
            freqIndex = 4;
        } else if (m_howLongDidIFuckingMove < 60.0f) {
            m_frequency = 1.0f;
            freqIndex = 5;
        } else if (m_howLongDidIFuckingMove < 70.0f){
            m_frequency = 1.1f;
            freqIndex = 6;
        } else{
            m_frequency = 0.0f;
            m_output = 0.0f;
            return;
        }

        m_phase += m_frequency * TEST_DT;
        m_phase = m_phase - floorf(m_phase);

        if (m_phase < 0.0f) {
            m_phase += 1.0f;
        }

        m_output = m_peakValue * sinf(2.0f * MATH_PI * m_phase);

        m_targetYawAngle = GSRLMath::normalizeDeltaAngle(m_output);

        fp32 error = GSRLMath::normalizeDeltaAngle(m_targetYawAngle - m_smallYawRealAngle);
        m_errorIntegral[freqIndex] += TEST_DT * fabsf(error);
    }
}

