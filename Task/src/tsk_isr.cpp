/**
 ******************************************************************************
 * @file           : tsk_isr.cpp
 * @brief          : 中断服务程序
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */
/* Includes ------------------------------------------------------------------*/
#include "tsk_isr.hpp"
#include "tsk_microros.h"

/* Typedef -------------------------------------------------------------------*/

/* Define --------------------------------------------------------------------*/

/* Macro ---------------------------------------------------------------------*/

/* Variables -----------------------------------------------------------------*/
extern Gimbal gimbal;

/* Function prototypes -------------------------------------------------------*/

/* User code -----------------------------------------------------------------*/
void dr16RxCallback(uint8_t *Buffer, uint16_t Length)
{
    gimbal.receiveRemoteControlDataFromISR(Buffer, Length);
}

volatile uint32_t can1_rx_cnt = 0, can2_rx_cnt = 0;

// ===== 大 yaw 离线诊断（2026-05-08 王） =====
// 用 LiveWatch 看这几个变量；定位完后整段可删
volatile uint32_t dbg_lk141_rx_cnt       = 0;       // 0x141 总收到帧数
volatile uint8_t  dbg_lk141_last_cmd     = 0;       // 最近一帧 cmd 字节
volatile uint8_t  dbg_lk141_last_data[8] = {0};     // 最近一帧 8 字节原始数据
volatile uint8_t  dbg_lk141_unknown_cmd  = 0;       // 最近一个未识别的 cmd 字节

void can1RxCallback(can_rx_message_t *pRxMsg)
{
    can1_rx_cnt++;

    if (pRxMsg->header.StdId == 0x141) {
        dbg_lk141_rx_cnt++;
        dbg_lk141_last_cmd = pRxMsg->data[0];
        for (int i = 0; i < 8; i++) dbg_lk141_last_data[i] = pRxMsg->data[i];

        const uint8_t c = pRxMsg->data[0];
        const bool known = (c == 0x9C) || (c >= 0xA0 && c <= 0xA8) || (c == 0xAD) || (c == 0x8C);
        if (!known) dbg_lk141_unknown_cmd = c;
    }

    if (gimbal.receiveGimbalMotorDataFromISR(pRxMsg)) {
        gsrlMicroROSEncoderUpdated();
    }
}

void can2RxCallback(can_rx_message_t *pRxMsg)       
{
    can2_rx_cnt++;
    // gimbal.receiveGimbalMotorDataFromISR(pRxMsg);
    gimbal.receiveChassisDataFromISR(pRxMsg);
}