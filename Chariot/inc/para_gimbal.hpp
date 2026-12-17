/**
 ******************************************************************************
 * @file           : para_gimbal.hpp
 * @brief          : 云台参数宏定义，方便修改调参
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
#include "math_const.h"

/* Defines -------------------------------------------------------------------*/
/******************************************************************************
 *                        视觉自瞄话题配置
 ******************************************************************************/
// 视觉自瞄指令订阅话题：
// "/auto_aim/command"  轮腿同款新协议
// "/autoaim/target1"   旧哨兵协议
// 可在编译选项中覆盖 -DGIMBAL_AUTO_AIM_COMMAND_TOPIC=\"/autoaim/target1\"
#ifndef GIMBAL_AUTO_AIM_COMMAND_TOPIC
#define GIMBAL_AUTO_AIM_COMMAND_TOPIC "/auto_aim/command"
#endif

/******************************************************************************
 *                            CAN ID
 ******************************************************************************/
#define GIMBAL_TO_CHASSIS_CAN_ID 0x150 // 云台->底盘
#define GIMBAL_TO_CHASSIS_CAN_ID_TWO 0x151 //云台->底盘是否无力
#define CHASSIS_TO_GIMBAL_CAN_ID       0x250 // 底盘->云台（比赛状态/血量/热量）
#define CHASSIS_TO_GIMBAL_EVENT_CAN_ID 0x251 // 底盘->云台（允许发弹量/事件数据）
#define CHASSIS_TO_GIMBAL_SHOOT_CAN_ID 0x252 // 底盘->云台（弹丸初速度抢发）

/******************************************************************************
 *                            PID参数
 ******************************************************************************/
// 云台大Yaw电机
#define BIG_YAW_OUTER_KP             15.0f    
#define BIG_YAW_OUTER_KI             0.0f 
#define BIG_YAW_OUTER_KD             7.0f     
#define BIG_YAW_OUTER_INTEGRAL_LIMIT 0.0f
#define BIG_YAW_OUTER_OUTPUT_LIMIT   100.0f
#define BIG_YAW_INNER_KP             400.0f
#define BIG_YAW_INNER_KI             0.0f
#define BIG_YAW_INNER_KD             0.0f
#define BIG_YAW_INNER_INTEGRAL_LIMIT 0.0f
#define BIG_YAW_INNER_OUTPUT_LIMIT   800.0f
// 云台小Yaw电机
#define SMALL_YAW_OUTER_KP             390.0f // 外环（已固定）
#define SMALL_YAW_OUTER_KI             0.0f   
#define SMALL_YAW_OUTER_KD             2500.0f
#define SMALL_YAW_OUTER_KD_DEAD        0.0f    // Dead小YAW模式外环KD，避免编码器差分噪声
#define SMALL_YAW_OUTER_INTEGRAL_LIMIT 0.0f
#define SMALL_YAW_OUTER_OUTPUT_LIMIT   15.0f
#define SMALL_YAW_INNER_KP             2000.0f
#define SMALL_YAW_INNER_KI             1.0f
#define SMALL_YAW_INNER_KD             0.0f
#define SMALL_YAW_INNER_OUTPUT_LIMIT   25000.0f
#define SMALL_YAW_INNER_INTEGRAL_LIMIT 1000.0f
// 云台Pitch电机
#define PITCH_OUTER_KP                  80.0f
#define PITCH_OUTER_KI                  0.065f
#define PITCH_OUTER_KD                  100.0f
#define PITCH_OUTER_OUT_LIMIT           15.0f
#define PITCH_OUTER_IOUT_LIMIT          1.0f
#define PITCH_INNER_KP                  0.8f
#define PITCH_INNER_KI                  0.0f
#define PITCH_INNER_KD                  0.0f
#define PITCH_INNER_OUT_LIMIT           10.0f
#define PITCH_INNER_IOUT_LIMIT          0.0f
#define PITCH_OUTER_LOWPASS_FILTER_PARA 0.99f
#define PITCH_INNER_LOWPASS_FILTER_PARA 0.99f
// 底盘跟随PID参数
#define CHASSIS_FOLLOW_KP         2.0f  //鱼2.0
#define CHASSIS_FOLLOW_KI         0.0f
#define CHASSIS_FOLLOW_KD         0.0f  //鱼0.1
#define CHASSIS_FOLLOW_OUT_LIMIT  1.0f
#define CHASSIS_FOLLOW_IOUT_LIMIT 0.2f

//底盘跟随参数
#define CHASSIS_FOLLOW_DEADZONE_RAD (5.0f * MATH_PI / 180.0f)                             //单边死区，需要大于线性插值区间，可调参
#define CHASSIS_FOLLOW_LINEAR_INTERPOLATION_FROM_CLIFFPOINT_RAD (3.0f * MATH_PI / 180.0f) //线性插值区间宽度，即距离死区边界（跳变点）的角度，可调参                         //迟滞死区宽度，退出死区的阈值比进入死区高出此值，可调参
#define CHASSIS_FOLLOW_LINEAR_INTERPOLATION_START_RAD (CHASSIS_FOLLOW_DEADZONE_RAD - CHASSIS_FOLLOW_LINEAR_INTERPOLATION_FROM_CLIFFPOINT_RAD) //线性插值起始角度（距原点），过程量，无需手动修改
#define K_CHASSIS_LINEAR_INTERPOLATION (CHASSIS_FOLLOW_DEADZONE_RAD / CHASSIS_FOLLOW_LINEAR_INTERPOLATION_FROM_CLIFFPOINT_RAD)                //斜率，过程量
#define CHASSIS_FOLLOW_HYSTERESIS_RAD (1.0f * MATH_PI / 180.0f)                                                                                //迟滞宽度：退出死区阈值比进入死区高出此值，可调参
#define CHASSIS_FOLLOW_FF_GAIN 0.06f                                                                                                           //大Yaw角速度前馈增益，可调参
#define CHASSIS_FOLLOW_ANGLE_OFFSET_RAD (90.0f * MATH_PI / 180.0f)//底盘跟随相对于大yaw的朝向                                                                        //底盘跟随目标角度偏移，正值=顺时针偏移，负值=逆时针偏移，可调参
#define CHASSIS_SPINNING_VELOCITY 1.0f

#define BIG_YAW_LIMTED_ERROR 45.0f * MATH_PI / 180

/******************************************************************************
 *                        上位机目标滤波
 ******************************************************************************/
// controlLoop 周期（tsk_gimbal 中 1 tick = 1 ms）
#define GIMBAL_CONTROL_PERIOD_S         0.001f
// 视觉 yaw 目标一阶低通时间常数，越大越平滑，瞄准滞后越大
#define AUTO_TARGET_LPF_TIME_CONSTANT_S 0.020f
#define AUTO_TARGET_LPF_ALPHA           (GIMBAL_CONTROL_PERIOD_S / (GIMBAL_CONTROL_PERIOD_S + AUTO_TARGET_LPF_TIME_CONSTANT_S))

/******************************************************************************
 *                            电机参数
 ******************************************************************************/
#define LK_BIG_YAW_MOTOR_ID             1
#define BIG_YAW_GEARBOX_RATIO           1
#define SMALL_YAW_MOTOR_ID              2
#define SMALL_YAW_GEARBOX_RATIO         1
#define PITCH_MOTOR_CONTROL_ID          3
#define FRICTION_LEFT_MOTOR_CONTROL_ID  2
#define FRICTION_RIGHT_MOTOR_CONTROL_ID 1
#define RAMMER_MOTOR_CONTROL_ID         3

#define SMALL_YAW_ZONE_HALF_RAD   (15.0f * 3.1415926f / 180.0f) // 小YAW独立控制区半角，超出后才联动大YAW
#define BIG_YAW_WEIGHT_RATIO            0.005f // 大云台对小云台的惯性补偿权重
#define SMALL_YAW_WEIGHT_RATIO          0.10f  // 小云台对大云台的惯性补偿权重
#define SMALL_YAW_ZERO_RAD              3.17f   // 小云台归中时的原始角度值
#define PITCH_MOTOR_ORIGIN_ANGLE_RAD    0.0f

// 发射系统电机参数
// 摩擦轮
#define FRICTION_KP         300.0f
#define FRICTION_KI         10.0f
#define FRICTION_KD         0.0f
#define FRICTION_OUT_LIMIT  15000.0f
#define FRICTION_IOUT_LIMIT 2000.0f
// 拨弹轮
#define RAMMER_OUTER_KP         150.0f    // 外环：圈数误差→目标角速度，调大加快响应
#define RAMMER_OUTER_KI         0.0f
#define RAMMER_OUTER_KD         40.0f
#define RAMMER_OUTER_OUT_LIMIT  10.0f   // 最大角速度指令(rad/s)，控制单发/连发最高速度
#define RAMMER_OUTER_IOUT_LIMIT 0.2f
#define RAMMER_INNER_KP         6000.0f
#define RAMMER_INNER_KI         0.0f
#define RAMMER_INNER_KD         0.0f
#define RAMMER_INNER_OUT_LIMIT  30384.0f
#define RAMMER_INNER_IOUT_LIMIT 5000.0f 
/******************************************************************************
 *                            IMU及运动解算参数
 ******************************************************************************/
// ahrs
#define MAHONY_KP 1.0f // Mahony PI补偿器比例增益
#define MAHONY_KI 0.0f // Mahony PI补偿器积分增益
//  IMU校准
#define IMU_CALIBRATION_WAITING_TIMES       357u // IMU校准等待循环次数
#define IMU_CALIBRATION_STATISTICSING_TIMES 3u   // IMU校准统计循环次数
/******************************************************************************
 *                            遥控器灵敏度
 ******************************************************************************/
#define DT7_STICK_PITCH_SENSITIVITY   0.002f
#define DT7_STICK_YAW_SENSITIVITY     0.002f
#define DT7_CHASSIS_SPEED_SENSITIVITY 1.0f
/******************************************************************************
 *                            云台角度限制
 ******************************************************************************/
#define PITCH_UPPER_LIMIT 0.506f
#define PITCH_LOWER_LIMIT -0.32f

/******************************************************************************
 *                            发射机构参数
 ******************************************************************************/
// 摩擦轮目标角速度
#define FRICTION_TARGET_ANGULAR_VELOCITY 610.0f  
// 单发/连续单发模式参数（移植自轮腿，正向 = 上弹方向）
// 一圈八个齿，motor类里面未对currentangle做减速比处理但是对currentangularvelocity做了，所以每发转角要乘减速比
#define RAMMER_SINGLE_SHOT_REVOLUTIONS (0.125f * 36.0f)
#define RAMMER_CONTINUOUS_SHOT_INTERVAL        0.1f             // 连续单发每发间隔(s)，从目标前移开始计时
#define RAMMER_SINGLE_SHOT_MIN_INTERVAL        0.05f            // 单发模式两发最小间隔(s)
#define RAMMER_CALIBRATION_SPEED               (2.0f * MATH_PI) // 校准反向速度(rad/s，输出轴)
#define RAMMER_CALIBRATION_STALL_TIMEOUT       0.5f             // 校准堵转检测时间(s)
#define RAMMER_SINGLE_ARRIVAL_THRESHOLD        0.25f            // 单发到位判定位置误差(电机圈)
#define RAMMER_SINGLE_POSITION_ERROR_THRESHOLD 0.25f            // 单发卡弹检测位置误差阈值(电机圈)
#define RAMMER_STUCK_TIMEOUT                   0.5f             // 怀疑→确认卡弹的持续时长(s)
#define RAMMER_REVERT_TIME                     0.7f             // 确认卡弹后的退弹时长(s)
#define RAMMER_STUCK_REVERT_ANGULAR_VELOCITY   0.56f            // 退弹速度(rad/s，输出轴)，0.7s≈0.39rad≈半齿
#define RAMMER_STUCK_REGRID_RATIO              0.5f             // 退弹后剩余行程不足该比例×一齿时补一齿
#define RAMMER_STUCK_COOLDOWN_TIME             0.4f             // 每次卡弹尝试后的零电流冷却时长(s)
