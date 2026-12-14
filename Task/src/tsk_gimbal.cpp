/**
 ******************************************************************************
 * @file           : tsk_gimbal.cpp
 * @brief          : 测试任务
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */
/* Includes ------------------------------------------------------------------*/
#include "Define/def_bmi088.h"
#include "alg_filter.hpp"
#include "alg_pid.hpp"
#include "crt_gimbal.hpp"
#include "dvc_buzzer.hpp"
#include "dvc_motor.hpp"
#include "dvc_imu.hpp"
#include "para_gimbal.hpp"
#include "gimbal_command.hpp"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* Define --------------------------------------------------------------------*/
/******************************************************************************
 *                            电机相关
 ******************************************************************************/
/* PID ---------------------------------------------*/
CascadePID ::PIDParam bigYawOuterAnglePIDParam = { // 大yawPID参数
    BIG_YAW_OUTER_KP,
    BIG_YAW_OUTER_KI,
    BIG_YAW_OUTER_KD,
    BIG_YAW_OUTER_OUTPUT_LIMIT,
    BIG_YAW_OUTER_INTEGRAL_LIMIT};

CascadePID ::PIDParam bigYawInnerSpeedPIDParam = {

    BIG_YAW_INNER_KP,
    BIG_YAW_INNER_KI,
    BIG_YAW_INNER_KD,
    BIG_YAW_INNER_OUTPUT_LIMIT,
    BIG_YAW_INNER_INTEGRAL_LIMIT};

CascadePID ::PIDParam smallYawOuterAnglePIDParam = {
    // 小yawPID参数
    SMALL_YAW_OUTER_KP,
    SMALL_YAW_OUTER_KI,
    SMALL_YAW_OUTER_KD,
    SMALL_YAW_OUTER_OUTPUT_LIMIT,
    SMALL_YAW_OUTER_INTEGRAL_LIMIT};

CascadePID ::PIDParam smallYawInnerSpeedPIDParam = {
    SMALL_YAW_INNER_KP,
    SMALL_YAW_INNER_KI,
    SMALL_YAW_INNER_KD,
    SMALL_YAW_INNER_OUTPUT_LIMIT,
    SMALL_YAW_INNER_INTEGRAL_LIMIT};

CascadePID ::PIDParam pitchOuterAnglePIDParam = {
    // pitchPID参数
    PITCH_OUTER_KP,
    PITCH_OUTER_KI,
    PITCH_OUTER_KD,
    PITCH_OUTER_OUT_LIMIT,
    PITCH_OUTER_IOUT_LIMIT};

CascadePID ::PIDParam pitchInnerSpeedPIDParam = {
    PITCH_INNER_KP,
    PITCH_INNER_KI,
    PITCH_INNER_KD,
    PITCH_INNER_OUT_LIMIT,
    PITCH_INNER_IOUT_LIMIT};

SimplePID ::PIDParam chassisFollowPIDParam = {
    CHASSIS_FOLLOW_KP,
    CHASSIS_FOLLOW_KI,
    CHASSIS_FOLLOW_KD,
    CHASSIS_FOLLOW_OUT_LIMIT,
    CHASSIS_FOLLOW_IOUT_LIMIT};

SimplePID::PIDParam frictionPIDParam = {
    FRICTION_KP,        // Kp
    FRICTION_KI,        // Ki
    FRICTION_KD,        // Kd
    FRICTION_OUT_LIMIT, // outputLimit
    FRICTION_IOUT_LIMIT // intergralLimit
};
CascadePID::PIDParam rammerOuterParam = {
    RAMMER_OUTER_KP,
    RAMMER_OUTER_KI,
    RAMMER_OUTER_KD,
    RAMMER_OUTER_OUT_LIMIT,
    RAMMER_OUTER_IOUT_LIMIT};
CascadePID::PIDParam rammerInnerParam = {
    RAMMER_INNER_KP,
    RAMMER_INNER_KI,
    RAMMER_INNER_KD,
    RAMMER_INNER_OUT_LIMIT,
    RAMMER_INNER_IOUT_LIMIT};
// Yaw
CascadePID bigYawPID(bigYawOuterAnglePIDParam, bigYawInnerSpeedPIDParam, nullptr, nullptr);
CascadePID smallYawPID(smallYawOuterAnglePIDParam, smallYawInnerSpeedPIDParam, nullptr, nullptr);
// Pitch
LowPassFilter<fp32> pitchOuterLPF(PITCH_OUTER_LOWPASS_FILTER_PARA);
LowPassFilter<fp32> pitchInnerLPF(PITCH_INNER_LOWPASS_FILTER_PARA);
CascadePID pitchPID(pitchOuterAnglePIDParam, pitchInnerSpeedPIDParam, &pitchOuterLPF, &pitchInnerLPF);
// Chassis
SimplePID chassisFollowPID(SimplePID::PID_POSITION, chassisFollowPIDParam, nullptr);
// Friction
SimplePID leftFrictionPID(SimplePID::PID_POSITION, frictionPIDParam);
SimplePID rightFrictionPID(SimplePID::PID_POSITION, frictionPIDParam);
// Rammer
SimplePID rammerPID(SimplePID::PID_POSITION, rammerInnerParam);

/* Motor ---------------------------------------------*/
MotorLKMG bigYawMotor(LK_BIG_YAW_MOTOR_ID, &bigYawPID, 30666, BIG_YAW_GEARBOX_RATIO);
MotorGM6020 smallYawMotor(SMALL_YAW_MOTOR_ID, &smallYawPID, 4735 + 2731);
MotorDM4310 pitchMotor(PITCH_MOTOR_CONTROL_ID, PITCH_MOTOR_CONTROL_ID + 0x10, 3.141593, 40.0f, 15.0f, &pitchPID);
MotorM3508 frictionLeftMotor(FRICTION_LEFT_MOTOR_CONTROL_ID, &leftFrictionPID);
MotorM3508 frictionRightMotor(FRICTION_RIGHT_MOTOR_CONTROL_ID, &rightFrictionPID);
MotorM3508 rammerMotor(RAMMER_MOTOR_CONTROL_ID, &rammerPID, 0, 36.0f);
/******************************************************************************
 *                            IMU相关
 ******************************************************************************/
Mahony myahrs(
    0.0f,      // 给定刷新频率，给0则为自动识别频率（DWT自动计时）
    0,         // 加速度计低通滤波系数，0为使用DJI默认系数
    MAHONY_KP, // PI补偿器比例增益
    MAHONY_KI  // PI补偿器积分增益
);

// 初始化IMU
BMI088::CalibrationInfo cali = {
    {0.0f, 0.0f, 0.0f}, // gyroOffset
    {0.0f, 0.0f, 0.0f}, // accelOffset
    {0.0f, 0.0f, 0.0f}, // magnetOffset
    {GSRLMath::Matrix33f::ROTATION, MATH_PI / 2.0f, {0.0f, 0.0f, 1.0f}}}; // 纠正C板绕Z轴逆时针安装90°误差

BMI088 imu(&myahrs,
           {&hspi1, GPIOA, GPIO_PIN_4},
           {&hspi1, GPIOB, GPIO_PIN_0},
           cali,
           nullptr,  // errorCallback（如果它是函数指针/可为空类型）
           nullptr); // magnet

GimbalCommandState gimbalCommand;
Buzzer buzzer(&htim4, TIM_CHANNEL_3, 84000000U, false);

// VoFa
Vofa<9> vofa;

Gimbal gimbal(&bigYawMotor, &smallYawMotor, &pitchMotor, &chassisFollowPID, &rammerMotor, &frictionLeftMotor, &frictionRightMotor, &imu, &gimbalCommand, &buzzer, &vofa, &smallYawPID);
/* Variables -----------------------------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/* User code -----------------------------------------------------------------*/

extern "C" void gimbal_task(void *argument)
{
    gimbal.init();
    TickType_t taskLastWakeTime = xTaskGetTickCount();
    while (1) {
        gimbal.controlLoop();
        vTaskDelayUntil(&taskLastWakeTime, 1); // 确保任务以定周期1ms运行
    }
}
