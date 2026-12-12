/**
 ******************************************************************************
 * @file           : dvc_remotecontrol.cpp
 * @brief          : 遥控器驱动
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */
/* Includes ------------------------------------------------------------------*/
#include "dvc_remotecontrol.hpp"
#include "alg_crc.hpp"
#include <cstring>

/* Typedef -------------------------------------------------------------------*/

/* Define --------------------------------------------------------------------*/

/* Macro ---------------------------------------------------------------------*/

/* Variables -----------------------------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/* User code -----------------------------------------------------------------*/

/******************************************************************************
 *                          RemoteControl遥控器基类实现
 ******************************************************************************/

RemoteControl::SwitchEvent2Pos RemoteControl::judgeEvent(SwitchStatus2Pos currentStatus, SwitchStatus2Pos lastStatus)
{
    if (lastStatus == SwitchStatus2Pos::SWITCH_ERROR) return SwitchEvent2Pos::SWITCH_NO_CHANGE;
    // SwitchEvent2Pos枚举值:
    // SWITCH_UP     = 1
    // SWITCH_DOWN   = 2
    // SWITCH_ERROR  = -1
    if (currentStatus == SwitchStatus2Pos::SWITCH_ERROR) {
        return SwitchEvent2Pos::SWITCH_EVENT_STATUS_ERROR;
    }
    // 使用枚举值差值判断跳变事件
    switch (static_cast<int8_t>(currentStatus) - static_cast<int8_t>(lastStatus)) {
        case 0:
            return SwitchEvent2Pos::SWITCH_NO_CHANGE;
        case -1:
            return SwitchEvent2Pos::SWITCH_TOGGLE_DOWN_UP;
        case 1:
            return SwitchEvent2Pos::SWITCH_TOGGLE_UP_DOWN;
        default:
            return SwitchEvent2Pos::SWITCH_EVENT_OUT_OF_RANGE_ERROR;
    }
}

/**
 * @brief 根据当前状态和上一次状态返回拨杆的跳变事件
 * @note 本函数为内部函数, 请勿在外部调用
 */
RemoteControl::SwitchEvent3Pos RemoteControl::judgeEvent(SwitchStatus3Pos currentStatus, SwitchStatus3Pos lastStatus)
{
    if (lastStatus == SwitchStatus3Pos::SWITCH_ERROR) return SwitchEvent3Pos::SWITCH_NO_CHANGE;
    // SwitchEvent3Pos枚举值:
    // SWITCH_UP     = 1
    // SWITCH_DOWN   = 2
    // SWITCH_MIDDLE = 3
    // SWITCH_ERROR  = -1
    if (currentStatus == SwitchStatus3Pos::SWITCH_ERROR) {
        return SwitchEvent3Pos::SWITCH_EVENT_STATUS_ERROR;
    }
    // 使用枚举值差值判断跳变事件
    switch (static_cast<int8_t>(currentStatus) - static_cast<int8_t>(lastStatus)) {
        case 0:
            return SwitchEvent3Pos::SWITCH_NO_CHANGE;
        case -2:
            return SwitchEvent3Pos::SWITCH_TOGGLE_MIDDLE_UP;
        case -1:
            return SwitchEvent3Pos::SWITCH_TOGGLE_MIDDLE_DOWN;
        case 1:
            return SwitchEvent3Pos::SWITCH_TOGGLE_DOWN_MIDDLE;
        case 2:
            return SwitchEvent3Pos::SWITCH_TOGGLE_UP_MIDDLE;
        default:
            return SwitchEvent3Pos::SWITCH_EVENT_OUT_OF_RANGE_ERROR;
    }
}

/**
 * @brief 根据当前状态和上一次状态返回按键的跳变事件
 * @note 本函数为内部函数, 请勿在外部调用
 */
RemoteControl::KeyEvent RemoteControl::judgeEvent(KeyStatus currentStatus, KeyStatus lastStatus)
{
    if (lastStatus == KeyStatus::KEY_ERROR) return KeyEvent::KEY_NO_CHANGE;
    switch (static_cast<int8_t>(currentStatus) - static_cast<int8_t>(lastStatus)) {
        case 0:
            return KeyEvent::KEY_NO_CHANGE;
        case -1:
            return KeyEvent::KEY_TOGGLE_PRESS_RELEASE;
        case 1:
            return KeyEvent::KEY_TOGGLE_RELEASE_PRESS;
        default:
            return KeyEvent::KEY_NO_CHANGE;
    }
}

void RemoteControl::updateKeyboard(Keyboard &keys, uint16_t bits)
{
    for (auto &key : keys) {
        updateInput(key.status, key.event, static_cast<KeyStatus>(bits & 1U));
        bits >>= 1;
    }
}

/**
 * @brief 应用摇杆死区
 * @param stickValue 处理前摇杆输入值，范围[-1.0, 1.0]
 * @return fp32 移除死区后的摇杆值，重映射到范围[-1.0, 1.0]
 */
fp32 RemoteControl::applyStickDeadZone(fp32 stickValue)
{
    if (fabs(stickValue) < m_stickDeadZone) {
        return 0.0f;
    }
    if (stickValue > 0.0f) {
        return (stickValue - m_stickDeadZone) / (1.0f - m_stickDeadZone);
    }
    return (stickValue + m_stickDeadZone) / (1.0f - m_stickDeadZone);
}

/******************************************************************************
 *                           DR16RemoteControl类实现
 ******************************************************************************/

/**
 * @brief 构造函数，设置摇杆死区
 */
DR16RemoteControl::DR16RemoteControl(fp32 stickDeadZone)
    : FramedRemoteControl(stickDeadZone) {}

DR16RemoteControl::FrameStatus DR16RemoteControl::checkFrame(const DR16OriginalRxData &frame) const
{
    if (!frame.Switch_1 || !frame.Switch_2 || frame.Mouse_Left_Key > 1 || frame.Mouse_Right_Key > 1)
        return FrameStatus::Invalid;
    return FrameStatus::Online;
}

void DR16RemoteControl::applyFrame(const DR16OriginalRxData &frame)
{
    m_controls.rightStickX       = (fp32)(frame.Channel_0 - 1024) / 660.0f;
    m_controls.rightStickY       = (fp32)(frame.Channel_1 - 1024) / 660.0f;
    m_controls.leftStickX        = (fp32)(frame.Channel_2 - 1024) / 660.0f;
    m_controls.leftStickY        = (fp32)(frame.Channel_3 - 1024) / 660.0f;
    m_controls.scrollWheel       = (fp32)(frame.Channel_4 - 1024) / 660.0f;
    m_controls.mouseXSpeed       = (fp32)(frame.Mouse_X / 32768.0f);
    m_controls.mouseYSpeed       = (fp32)(frame.Mouse_Y / 32768.0f);
    m_controls.mouseWheelSpeed   = (fp32)(frame.Mouse_Z / 32768.0f);

    updateInput(m_controls.rightSwitchStatus, m_controls.rightSwitchEvent, (SwitchStatus3Pos)frame.Switch_2);
    updateInput(m_controls.leftSwitchStatus, m_controls.leftSwitchEvent, (SwitchStatus3Pos)frame.Switch_1);
    updateInput(m_controls.mouseLeftKeyStatus, m_controls.mouseLeftKeyEvent, (KeyStatus)frame.Mouse_Left_Key);
    updateInput(m_controls.mouseRightKeyStatus, m_controls.mouseRightKeyEvent, (KeyStatus)frame.Mouse_Right_Key);
    updateKeyboard(m_controls.keyboard, frame.Keyboard_Key);
}

/******************************************************************************
 *                          ET08ARemoteControl类实现
 ******************************************************************************/

/**
 * @brief 双参数构造函数，自定义通道配置
 * @param config 遥控器通道配置结构体
 * @param stickDeadZone 遥控器摇杆死区, 范围:[0.0, 1.0), 默认0.0f
 */
ET08ARemoteControl::ET08ARemoteControl(Config config, fp32 stickDeadZone)
    : FramedRemoteControl(stickDeadZone), m_protocolData{}, m_config(config) {}

/**
 * @brief 单参数构造函数，使用默认通道配置
 * @param stickDeadZone 遥控器摇杆死区, 范围:[0.0, 1.0), 默认0.0f
 */
ET08ARemoteControl::ET08ARemoteControl(fp32 stickDeadZone)
    : ET08ARemoteControl(Config{}, stickDeadZone) {}

ET08ARemoteControl::FrameStatus ET08ARemoteControl::checkFrame(const ET08ARawPacket &frame) const
{
    if (frame.startByte != 0x0F) return FrameStatus::Invalid;
    return frame.stopByte == 0x0F ? FrameStatus::Offline : FrameStatus::Online;
}

void ET08ARemoteControl::applyFrame(const ET08ARawPacket &frame)
{
    parseET08AProtocol(frame.data, m_protocolData);

    // ET08A遥控器通道值范围是[353, 1694], 中点1024
    // 为保证数值在[-1.0, 1.0]范围内且保证线性性, 取较大的下限偏移量671, 最终归一化数值范围是[-1.0, 0.9985]
    m_controls.rightStickX = (m_protocolData.rightStickX - 1024) / 671.0f;
    m_controls.rightStickY = (m_protocolData.rightStickY - 1024) / 671.0f;
    m_controls.leftStickX  = (m_protocolData.leftStickX - 1024) / 671.0f;
    m_controls.leftStickY  = (m_protocolData.leftStickY - 1024) / 671.0f;
    m_controls.knobLD      = (m_protocolData.knobLD - 1024) / 671.0f;
    m_controls.knobRD      = (m_protocolData.knobRD - 1024) / 671.0f;
    m_controls.trimmerT1   = (m_protocolData.trimmerT1 - 1024) / 671.0f;
    m_controls.trimmerT2   = (m_protocolData.trimmerT2 - 1024) / 671.0f;
    m_controls.trimmerT3   = (m_protocolData.trimmerT3 - 1024) / 671.0f;
    m_controls.trimmerT4   = (m_protocolData.trimmerT4 - 1024) / 671.0f;

    const auto lastSA = m_controls.switchSA;
    const auto lastSB = m_controls.switchSB;
    if (m_config.switchSASB != ET08AChannelIndex::CH_NONE) { // SA和SB复用通道, SB微调
        if (m_protocolData.switchSASB < 1024) {
            m_controls.switchSA = SwitchStatus2Pos::SWITCH_UP;
            switch ((m_protocolData.switchSASB - 151) / 201) {
                case 0:
                    m_controls.switchSB = SwitchStatus3Pos::SWITCH_UP;
                    break;
                case 1:
                    m_controls.switchSB = SwitchStatus3Pos::SWITCH_MIDDLE;
                    break;
                case 2:
                    m_controls.switchSB = SwitchStatus3Pos::SWITCH_DOWN;
                    break;
                default:
                    break;
            }
        } else {
            m_controls.switchSA = SwitchStatus2Pos::SWITCH_DOWN;
            switch ((m_protocolData.switchSASB - 1493) / 201) {
                case 0:
                    m_controls.switchSB = SwitchStatus3Pos::SWITCH_UP;
                    break;
                case 1:
                    m_controls.switchSB = SwitchStatus3Pos::SWITCH_MIDDLE;
                    break;
                case 2:
                    m_controls.switchSB = SwitchStatus3Pos::SWITCH_DOWN;
                    break;
                default:
                    break;
            }
        }
    } else { // SA和SB使用独立通道
        if (m_protocolData.switchSA < 1024) {
            m_controls.switchSA = SwitchStatus2Pos::SWITCH_UP;
        } else {
            m_controls.switchSA = SwitchStatus2Pos::SWITCH_DOWN;
        }
        if (m_protocolData.switchSB < 1024) {
            m_controls.switchSB = SwitchStatus3Pos::SWITCH_UP;
        } else if (m_protocolData.switchSB > 1024) {
            m_controls.switchSB = SwitchStatus3Pos::SWITCH_DOWN;
        } else {
            m_controls.switchSB = SwitchStatus3Pos::SWITCH_MIDDLE;
        }
    }
    m_controls.eventSA = judgeEvent(m_controls.switchSA, lastSA);
    m_controls.eventSB = judgeEvent(m_controls.switchSB, lastSB);

    const auto lastSC = m_controls.switchSC;
    const auto lastSD = m_controls.switchSD;
    if (m_config.switchSCSD != ET08AChannelIndex::CH_NONE) { // SC和SD复用通道, SC微调
        if (m_protocolData.switchSCSD < 1024) {
            m_controls.switchSD = SwitchStatus2Pos::SWITCH_UP;
            switch ((m_protocolData.switchSCSD - 151) / 201) {
                case 0:
                    m_controls.switchSC = SwitchStatus3Pos::SWITCH_UP;
                    break;
                case 1:
                    m_controls.switchSC = SwitchStatus3Pos::SWITCH_MIDDLE;
                    break;
                case 2:
                    m_controls.switchSC = SwitchStatus3Pos::SWITCH_DOWN;
                    break;
                default:
                    break;
            }
        } else {
            m_controls.switchSD = SwitchStatus2Pos::SWITCH_DOWN;
            switch ((m_protocolData.switchSCSD - 1493) / 201) {
                case 0:
                    m_controls.switchSC = SwitchStatus3Pos::SWITCH_UP;
                    break;
                case 1:
                    m_controls.switchSC = SwitchStatus3Pos::SWITCH_MIDDLE;
                    break;
                case 2:
                    m_controls.switchSC = SwitchStatus3Pos::SWITCH_DOWN;
                    break;
                default:
                    break;
            }
        }
    } else { // SC和SD使用独立通道
        if (m_protocolData.switchSC < 1024) {
            m_controls.switchSC = SwitchStatus3Pos::SWITCH_UP;
        } else if (m_protocolData.switchSC > 1024) {
            m_controls.switchSC = SwitchStatus3Pos::SWITCH_DOWN;
        } else {
            m_controls.switchSC = SwitchStatus3Pos::SWITCH_MIDDLE;
        }
        if (m_protocolData.switchSD < 1024) {
            m_controls.switchSD = SwitchStatus2Pos::SWITCH_UP;
        } else {
            m_controls.switchSD = SwitchStatus2Pos::SWITCH_DOWN;
        }
    }
    m_controls.eventSC = judgeEvent(m_controls.switchSC, lastSC);
    m_controls.eventSD = judgeEvent(m_controls.switchSD, lastSD);
}

/*
    @brief 解析ET08A遥控器协议数据
    @param buffer 原始协议数据缓冲区指针
*/
void ET08ARemoteControl::parseET08AProtocol(const uint8_t *buffer, ET08AProtocolData &out) const
{
    if (buffer == nullptr) return;

    uint16_t temp_ch[16];

    temp_ch[0]  = ((buffer[0] | buffer[1] << 8) & 0x07FF);
    temp_ch[1]  = ((buffer[1] >> 3 | buffer[2] << 5) & 0x07FF);
    temp_ch[2]  = ((buffer[2] >> 6 | buffer[3] << 2 | buffer[4] << 10) & 0x07FF);
    temp_ch[3]  = ((buffer[4] >> 1 | buffer[5] << 7) & 0x07FF);
    temp_ch[4]  = ((buffer[5] >> 4 | buffer[6] << 4) & 0x07FF);
    temp_ch[5]  = ((buffer[6] >> 7 | buffer[7] << 1 | buffer[8] << 9) & 0x07FF);
    temp_ch[6]  = ((buffer[8] >> 2 | buffer[9] << 6) & 0x07FF);
    temp_ch[7]  = ((buffer[9] >> 5 | buffer[10] << 3) & 0x07FF);
    temp_ch[8]  = ((buffer[11] | buffer[12] << 8) & 0x07FF);
    temp_ch[9]  = ((buffer[12] >> 3 | buffer[13] << 5) & 0x07FF);
    temp_ch[10] = ((buffer[13] >> 6 | buffer[14] << 2 | buffer[15] << 10) & 0x07FF);
    temp_ch[11] = ((buffer[15] >> 1 | buffer[16] << 7) & 0x07FF);
    temp_ch[12] = ((buffer[16] >> 4 | buffer[17] << 4) & 0x07FF);
    temp_ch[13] = ((buffer[17] >> 7 | buffer[18] << 1 | buffer[19] << 9) & 0x07FF);
    temp_ch[14] = ((buffer[19] >> 2 | buffer[20] << 6) & 0x07FF);
    temp_ch[15] = ((buffer[20] >> 5 | buffer[21] << 3) & 0x07FF);

    // 根据配置映射通道数据
    auto getChannelValue = [&temp_ch](ET08AChannelIndex index) -> uint16_t {
        return (index == ET08AChannelIndex::CH_NONE) ? 1024 : temp_ch[static_cast<uint8_t>(index)];
    };

    out.rightStickX = getChannelValue(m_config.rightStickJ1X);
    out.rightStickY = getChannelValue(m_config.rightStickJ2Y);
    out.leftStickX  = getChannelValue(m_config.leftStickJ4X);
    out.leftStickY  = getChannelValue(m_config.leftStickJ3Y);

    out.switchSA = getChannelValue(m_config.switchSA);
    out.switchSB = getChannelValue(m_config.switchSB);
    out.switchSC = getChannelValue(m_config.switchSC);
    out.switchSD = getChannelValue(m_config.switchSD);

    out.switchSASB = getChannelValue(m_config.switchSASB);
    out.switchSCSD = getChannelValue(m_config.switchSCSD);

    out.knobLD = getChannelValue(m_config.knobLD);
    out.knobRD = getChannelValue(m_config.knobRD);

    out.trimmerT1 = getChannelValue(m_config.trimmerT1);
    out.trimmerT2 = getChannelValue(m_config.trimmerT2);
    out.trimmerT3 = getChannelValue(m_config.trimmerT3);
    out.trimmerT4 = getChannelValue(m_config.trimmerT4);
}

/******************************************************************************
 *                         VT13RemoteControl类实现
 ******************************************************************************/

/**
 * @brief 构造函数，初始化所有成员变量
 */
VT13RemoteControl::VT13RemoteControl(fp32 stickDeadZone)
    : FramedRemoteControl(stickDeadZone) {}

VT13RemoteControl::FrameStatus VT13RemoteControl::checkFrame(const VT13OriginalRxData &frame) const
{
    if (frame.sof1 != SOF_1 || frame.sof2 != SOF_2) return FrameStatus::Invalid;
    return CRCCalculator::verifyCRC16(reinterpret_cast<const uint8_t *>(&frame), sizeof(frame))
               ? FrameStatus::Online : FrameStatus::Invalid;
}

void VT13RemoteControl::applyFrame(const VT13OriginalRxData &frame)
{
    m_controls.rightStickX       = (fp32)(frame.Channel_0 - 1024) / 660.0f;
    m_controls.rightStickY       = (fp32)(frame.Channel_1 - 1024) / 660.0f;
    m_controls.leftStickY        = (fp32)(frame.Channel_2 - 1024) / 660.0f;
    m_controls.leftStickX        = (fp32)(frame.Channel_3 - 1024) / 660.0f;
    m_controls.scrollWheel       = (fp32)(frame.Wheel - 1024) / 660.0f;
    m_controls.mouseXSpeed       = (fp32)(frame.Mouse_X / 32768.0f);
    m_controls.mouseYSpeed       = (fp32)(frame.Mouse_Y / 32768.0f);
    m_controls.mouseWheelSpeed   = (fp32)(frame.Mouse_Z / 32768.0f);

    updateInput(m_controls.modeSwitchStatus, m_controls.modeSwitchEvent, mapModeSwitch(frame.Mode_Switch));
    // 暂停键
    updateInput(m_controls.pauseKeyStatus, m_controls.pauseKeyEvent, (KeyStatus)frame.Pause);
    // 自定义按键(左)
    updateInput(m_controls.fn1KeyStatus, m_controls.fn1KeyEvent, (KeyStatus)frame.Fn_1);
    // 自定义按键(右)
    updateInput(m_controls.fn2KeyStatus, m_controls.fn2KeyEvent, (KeyStatus)frame.Fn_2);
    // 瞄准键
    updateInput(m_controls.triggerKeyStatus, m_controls.triggerKeyEvent, (KeyStatus)frame.Trigger);
    // 鼠标按键
    updateInput(m_controls.mouseLeftKeyStatus, m_controls.mouseLeftKeyEvent, (KeyStatus)frame.Mouse_Left);
    updateInput(m_controls.mouseRightKeyStatus, m_controls.mouseRightKeyEvent, (KeyStatus)frame.Mouse_Right);
    updateInput(m_controls.mouseMiddleKeyStatus, m_controls.mouseMiddleKeyEvent, (KeyStatus)frame.Mouse_Middle);
    // 键盘按键
    updateKeyboard(m_controls.keyboard, frame.Keyboard_Key);
}

/**
 * @brief 档位原始值到SwitchStatus3Pos的映射
 * @param raw 档位原始值 C:0 N:1 S:2
 * @return SwitchStatus3Pos 对应的拨杆状态
 */
RemoteControl::SwitchStatus3Pos VT13RemoteControl::mapModeSwitch(uint8_t raw)
{
    switch (raw) {
        case 0:
            return SwitchStatus3Pos::SWITCH_UP; // C档
        case 1:
            return SwitchStatus3Pos::SWITCH_MIDDLE; // N档
        case 2:
            return SwitchStatus3Pos::SWITCH_DOWN; // S档
        default:
            return SwitchStatus3Pos::SWITCH_ERROR;
    }
}
