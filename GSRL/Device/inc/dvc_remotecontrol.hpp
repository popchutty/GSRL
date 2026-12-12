/**
 ******************************************************************************
 * @file           : dvc_remotecontrol.hpp
 * @brief          : header file for dvc_remotecontrol.cpp
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */

/* Define to prevent recursive inclusion -------------------------------------*/
#pragma once

/* Includes ------------------------------------------------------------------*/
#include "gsrl_common.h"
#include <cstdint>
#include <cstring>
#include <math.h>

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 遥控器基类
 * @note 该类不可实例化
 */
class RemoteControl
{
public:
    // 遥控器双档拨杆状态
    enum class SwitchStatus2Pos : int8_t {
        SWITCH_UP = 1,
        SWITCH_DOWN,
        SWITCH_ERROR = -1 // 当前无有效输入
    };

    // 遥控器双档拨杆跳变事件
    enum class SwitchEvent2Pos : int8_t {
        SWITCH_NO_CHANGE,
        SWITCH_TOGGLE_UP_DOWN,
        SWITCH_TOGGLE_DOWN_UP,
        SWITCH_EVENT_NO_UPDATE_ERROR    = -1, // 检查RemoteControl::updateEvent()函数是否提前调用
        SWITCH_EVENT_STATUS_ERROR       = -2, // 检查当前或上一次拨杆状态是否为SWITCH_ERROR
        SWITCH_EVENT_OUT_OF_RANGE_ERROR = -3  // 检查当前或上一次拨杆状态是否超出枚举值范围(遥控数据解包错误)
    };

    // 遥控器三档拨杆状态
    enum class SwitchStatus3Pos : int8_t {
        SWITCH_UP = 1,
        SWITCH_DOWN,
        SWITCH_MIDDLE,
        SWITCH_ERROR = -1 // 当前无有效输入
    };

    // 遥控器三档拨杆跳变事件
    enum class SwitchEvent3Pos : int8_t {
        SWITCH_NO_CHANGE,
        SWITCH_TOGGLE_UP_MIDDLE,
        SWITCH_TOGGLE_MIDDLE_UP,
        SWITCH_TOGGLE_DOWN_MIDDLE,
        SWITCH_TOGGLE_MIDDLE_DOWN,
        SWITCH_EVENT_NO_UPDATE_ERROR    = -1, // 检查RemoteControl::updateEvent()函数是否提前调用
        SWITCH_EVENT_STATUS_ERROR       = -2, // 检查当前或上一次拨杆状态是否为SWITCH_ERROR
        SWITCH_EVENT_OUT_OF_RANGE_ERROR = -3  // 检查当前或上一次拨杆状态是否超出枚举值范围(遥控数据解包错误)
    };

    // 遥控器按键状态
    enum class KeyStatus : int8_t {
        KEY_RELEASE = 0,
        KEY_PRESS,
        KEY_ERROR = -1 // 当前无有效输入
    };

    // 遥控器按键跳变事件
    enum class KeyEvent : int8_t {
        KEY_NO_CHANGE,
        KEY_TOGGLE_PRESS_RELEASE,
        KEY_TOGGLE_RELEASE_PRESS,
        KEY_EVENT_NO_UPDATE_ERROR = -1 // 检查DR16RemoteControl::updateEvent()函数是否提前调用
    };

    enum class KeyboardKeyIndex : uint8_t {
        KEY_W = 0,
        KEY_S,
        KEY_A,
        KEY_D,
        KEY_SHIFT,
        KEY_CTRL,
        KEY_Q,
        KEY_E,
        KEY_R,
        KEY_F,
        KEY_G,
        KEY_Z,
        KEY_X,
        KEY_C,
        KEY_V,
        KEY_B,
        KEY_TOTAL_NUMBER // 键盘按键枚举值总数
    };

    virtual ~RemoteControl() = default;
    virtual void receiveRxDataFromISR(const uint8_t *data, size_t length) = 0;
    virtual void updateEvent() = 0;
    bool isConnected() const { return m_isConnected; }

protected:
    explicit RemoteControl(fp32 stickDeadZone) : m_stickDeadZone(stickDeadZone) {}
    template<class Status, class Event>
    void updateInput(Status &current, Event &event, Status next)
    {
        event = judgeEvent(next, current);
        current = next;
    }
    struct Key {
        KeyStatus status = KeyStatus::KEY_ERROR;
        KeyEvent event = KeyEvent::KEY_NO_CHANGE;
    };
    using Keyboard = Key[static_cast<size_t>(KeyboardKeyIndex::KEY_TOTAL_NUMBER)];
    void updateKeyboard(Keyboard &keys, uint16_t bits);

    bool m_isConnected = false;
    fp32 m_stickDeadZone;
    SwitchEvent2Pos judgeEvent(SwitchStatus2Pos currentStatus, SwitchStatus2Pos lastStatus);
    SwitchEvent3Pos judgeEvent(SwitchStatus3Pos currentStatus, SwitchStatus3Pos lastStatus);
    KeyEvent judgeEvent(KeyStatus currentStatus, KeyStatus lastStatus);
    fp32 applyStickDeadZone(fp32 stickValue);
};

// 中断只发布完整帧。控制周期开始时取一次快照，所有 getter 读取本周期的状态。
template<class Frame>
class FramedRemoteControl : public RemoteControl
{
protected:
    using RemoteControl::RemoteControl;
    enum class FrameStatus { Invalid, Online, Offline };
    virtual FrameStatus checkFrame(const Frame &) const { return FrameStatus::Online; }
    virtual void applyFrame(const Frame &frame) = 0;
    virtual void clearControls() = 0;

public:
    void receiveRxDataFromISR(const uint8_t *data, size_t length) final
    {
        if (!data || length != sizeof(Frame)) return;
        Frame frame;
        std::memcpy(&frame, data, sizeof(frame));
        const auto status = checkFrame(frame);
        if (status == FrameStatus::Invalid) return;
        const uint32_t now = HAL_GetTick();
        if (!m_online || now - m_receivedAt > timeoutMs) m_newConnection = true;
        m_online = status == FrameStatus::Online;
        m_receivedAt = now;
        m_pending = frame;
    }

    void updateEvent() final
    {
        Frame frame;
        const bool wasConnected = m_isConnected;
        const auto mask = __get_PRIMASK();
        __disable_irq();
        if (HAL_GetTick() - m_receivedAt > timeoutMs) m_online = false;
        m_isConnected = m_online;
        const bool reconnect = m_newConnection;
        m_newConnection = false;
        if (m_isConnected) frame = m_pending;
        __set_PRIMASK(mask);

        if (reconnect || (wasConnected && !m_isConnected)) clearControls();
        if (m_isConnected) applyFrame(frame);
    }

private:
    static constexpr uint32_t timeoutMs = 100;
    Frame m_pending{};
    uint32_t m_receivedAt = 0;
    bool m_online = false;
    bool m_newConnection = false;
};

struct DR16OriginalRxData {
    uint64_t Channel_0 : 11;
    uint64_t Channel_1 : 11;
    uint64_t Channel_2 : 11;
    uint64_t Channel_3 : 11;
    uint64_t Switch_2 : 2;
    uint64_t Switch_1 : 2;
    int16_t Mouse_X;
    int16_t Mouse_Y;
    int16_t Mouse_Z;
    uint64_t Mouse_Left_Key : 8;
    uint64_t Mouse_Right_Key : 8;
    uint64_t Keyboard_Key : 16;
    uint64_t Channel_4 : 11;
} __attribute__((packed));

/**
 * @brief 大疆DR16遥控器类，用于解码DR16遥控器接收数据
 * @note 使用前需确保receiveRxDataFromISR方法在对应UART接收中断服务函数中被调用
 */
class DR16RemoteControl : public FramedRemoteControl<DR16OriginalRxData>
{
public:
    using DR16OriginalRxData = ::DR16OriginalRxData;
    static_assert(sizeof(DR16OriginalRxData) == 18, "DR16 frame layout");

private:
    struct Controls {
        // DR16遥控器解码数据
        fp32 rightStickX{};
        fp32 rightStickY{};
        fp32 leftStickX{};
        fp32 leftStickY{};
        fp32 scrollWheel{};
        SwitchStatus3Pos rightSwitchStatus = SwitchStatus3Pos::SWITCH_ERROR;
        SwitchEvent3Pos rightSwitchEvent = SwitchEvent3Pos::SWITCH_NO_CHANGE;
        SwitchStatus3Pos leftSwitchStatus = SwitchStatus3Pos::SWITCH_ERROR;
        SwitchEvent3Pos leftSwitchEvent = SwitchEvent3Pos::SWITCH_NO_CHANGE;
        fp32 mouseXSpeed{};
        fp32 mouseYSpeed{};
        fp32 mouseWheelSpeed{};
        KeyStatus mouseLeftKeyStatus = KeyStatus::KEY_ERROR;
        KeyEvent mouseLeftKeyEvent = KeyEvent::KEY_NO_CHANGE;
        KeyStatus mouseRightKeyStatus = KeyStatus::KEY_ERROR;
        KeyEvent mouseRightKeyEvent = KeyEvent::KEY_NO_CHANGE;
        Keyboard keyboard{};
    } m_controls;

    void clearControls() override { m_controls = Controls{}; }
    FrameStatus checkFrame(const DR16OriginalRxData &frame) const override;
    void applyFrame(const DR16OriginalRxData &frame) override;

public:
    DR16RemoteControl(fp32 stickDeadZone = 0.0f);

    fp32 getRightStickX()
    {
        return applyStickDeadZone(m_controls.rightStickX);
    }
    fp32 getRightStickY()
    {
        return applyStickDeadZone(m_controls.rightStickY);
    }
    fp32 getLeftStickX()
    {
        return applyStickDeadZone(m_controls.leftStickX);
    }
    fp32 getLeftStickY()
    {
        return applyStickDeadZone(m_controls.leftStickY);
    }
    fp32 getScrollWheel()
    {
        return m_controls.scrollWheel;
    }
    SwitchStatus3Pos getRightSwitchStatus()
    {
        return m_controls.rightSwitchStatus;
    }
    SwitchEvent3Pos getRightSwitchEvent()
    {
        return m_controls.rightSwitchEvent;
    }
    SwitchStatus3Pos getLeftSwitchStatus()
    {
        return m_controls.leftSwitchStatus;
    }
    SwitchEvent3Pos getLeftSwitchEvent()
    {
        return m_controls.leftSwitchEvent;
    }
    fp32 getMouseX()
    {
        return m_controls.mouseXSpeed;
    }
    fp32 getMouseY()
    {
        return m_controls.mouseYSpeed;
    }
    fp32 getMouseWheel()
    {
        return m_controls.mouseWheelSpeed;
    }
    KeyStatus getMouseLeftKeyStatus()
    {
        return m_controls.mouseLeftKeyStatus;
    }
    KeyEvent getMouseLeftKeyEvent()
    {
        return m_controls.mouseLeftKeyEvent;
    }
    KeyStatus getMouseRightKeyStatus()
    {
        return m_controls.mouseRightKeyStatus;
    }
    KeyEvent getMouseRightKeyEvent()
    {
        return m_controls.mouseRightKeyEvent;
    }
    KeyStatus getKeyboardKeyStatus(KeyboardKeyIndex keyIndex)
    {
        return m_controls.keyboard[static_cast<uint8_t>(keyIndex)].status;
    }
    KeyEvent getKeyboardKeyEvent(KeyboardKeyIndex keyIndex)
    {
        return m_controls.keyboard[static_cast<uint8_t>(keyIndex)].event;
    }
};

struct ET08ARawPacket {
    uint8_t startByte;
    uint8_t data[22];
    uint8_t auxiliaryByte;
    uint8_t stopByte;
} __attribute__((packed));

static_assert(sizeof(ET08ARawPacket) == 25, "ET08A frame layout");

/**
 * @brief 天地飞ET08A遥控器类 (W.BUS)
 * @note 详细使用文档见Documentation/Device/ET08ARemoteControl.md
 */
class ET08ARemoteControl : public FramedRemoteControl<ET08ARawPacket>
{
public:
    // ET08A遥控器原始数据结构体
    using ET08ARawPacket = ::ET08ARawPacket;

    // ET08A通道索引枚举
    enum class ET08AChannelIndex : uint8_t {
        CH_1 = 0,
        CH_2,
        CH_3,
        CH_4,
        CH_5,
        CH_6,
        CH_7,
        CH_8,
        CH_NONE = 0xFF
    };

    // ET08A配置结构体
    struct Config {
        ET08AChannelIndex rightStickJ1X = ET08AChannelIndex::CH_1;
        ET08AChannelIndex rightStickJ2Y = ET08AChannelIndex::CH_3;
        ET08AChannelIndex leftStickJ3Y  = ET08AChannelIndex::CH_2;
        ET08AChannelIndex leftStickJ4X  = ET08AChannelIndex::CH_4;
        ET08AChannelIndex switchSA      = ET08AChannelIndex::CH_NONE;
        ET08AChannelIndex switchSB      = ET08AChannelIndex::CH_NONE;
        ET08AChannelIndex switchSC      = ET08AChannelIndex::CH_NONE;
        ET08AChannelIndex switchSD      = ET08AChannelIndex::CH_NONE;
        ET08AChannelIndex switchSASB    = ET08AChannelIndex::CH_5; // 复用SA和SB通道,SB微调
        ET08AChannelIndex switchSCSD    = ET08AChannelIndex::CH_6; // 复用SC和SD通道,SC微调
        ET08AChannelIndex knobLD        = ET08AChannelIndex::CH_7;
        ET08AChannelIndex knobRD        = ET08AChannelIndex::CH_8;
        ET08AChannelIndex trimmerT1     = ET08AChannelIndex::CH_NONE;
        ET08AChannelIndex trimmerT2     = ET08AChannelIndex::CH_NONE;
        ET08AChannelIndex trimmerT3     = ET08AChannelIndex::CH_NONE;
        ET08AChannelIndex trimmerT4     = ET08AChannelIndex::CH_NONE;
    };

private:
    struct ET08AProtocolData {
        uint16_t rightStickX;
        uint16_t rightStickY;
        uint16_t leftStickX;
        uint16_t leftStickY;
        uint16_t switchSA;
        uint16_t switchSB;
        uint16_t switchSC;
        uint16_t switchSD;
        uint16_t switchSASB;
        uint16_t switchSCSD;
        uint16_t knobLD;
        uint16_t knobRD;
        uint16_t trimmerT1;
        uint16_t trimmerT2;
        uint16_t trimmerT3;
        uint16_t trimmerT4;
    };

    ET08AProtocolData m_protocolData; // 解码后的协议数据缓存
    Config m_config;                  // 通道配置结构体

    struct Controls {
        // ET08A 特有控件数据
        SwitchStatus2Pos switchSA = SwitchStatus2Pos::SWITCH_ERROR;
        SwitchStatus2Pos switchSD = SwitchStatus2Pos::SWITCH_ERROR;
        SwitchEvent2Pos eventSA = SwitchEvent2Pos::SWITCH_NO_CHANGE;
        SwitchEvent2Pos eventSD = SwitchEvent2Pos::SWITCH_NO_CHANGE;
        SwitchStatus3Pos switchSB = SwitchStatus3Pos::SWITCH_ERROR;
        SwitchStatus3Pos switchSC = SwitchStatus3Pos::SWITCH_ERROR;
        SwitchEvent3Pos eventSB = SwitchEvent3Pos::SWITCH_NO_CHANGE;
        SwitchEvent3Pos eventSC = SwitchEvent3Pos::SWITCH_NO_CHANGE;
        fp32 knobLD{};
        fp32 knobRD{};
        fp32 trimmerT1{};
        fp32 trimmerT2{};
        fp32 trimmerT3{};
        fp32 trimmerT4{};

        // 标准遥控器数据
        fp32 rightStickX{};
        fp32 rightStickY{};
        fp32 leftStickX{};
        fp32 leftStickY{};
    } m_controls;

    void clearControls() override { m_controls = Controls{}; }
    void applyFrame(const ET08ARawPacket &frame) override;
    FrameStatus checkFrame(const ET08ARawPacket &frame) const override;

public:
    ET08ARemoteControl(Config config, fp32 stickDeadZone = 0.0f);
    ET08ARemoteControl(fp32 stickDeadZone = 0.0f);

    void parseET08AProtocol(const uint8_t *buffer, ET08AProtocolData &out) const;

    void setConfig(const Config &config)
    {
        m_config = config;
    }
    const Config &getConfig() const
    {
        return m_config;
    }
    SwitchStatus2Pos getSwitchSA()
    {
        return m_controls.switchSA;
    }
    SwitchStatus3Pos getSwitchSB()
    {
        return m_controls.switchSB;
    }
    SwitchStatus3Pos getSwitchSC()
    {
        return m_controls.switchSC;
    }
    SwitchStatus2Pos getSwitchSD()
    {
        return m_controls.switchSD;
    }
    SwitchEvent2Pos getSwitchEventSA()
    {
        return m_controls.eventSA;
    }
    SwitchEvent3Pos getSwitchEventSB()
    {
        return m_controls.eventSB;
    }
    SwitchEvent3Pos getSwitchEventSC()
    {
        return m_controls.eventSC;
    }
    SwitchEvent2Pos getSwitchEventSD()
    {
        return m_controls.eventSD;
    }
    fp32 getKnobLD()
    {
        return m_controls.knobLD;
    }
    fp32 getKnobRD()
    {
        return m_controls.knobRD;
    }
    fp32 getTrimmerT1()
    {
        return m_controls.trimmerT1;
    }
    fp32 getTrimmerT2()
    {
        return m_controls.trimmerT2;
    }
    fp32 getTrimmerT3()
    {
        return m_controls.trimmerT3;
    }
    fp32 getTrimmerT4()
    {
        return m_controls.trimmerT4;
    }
    // 标准获取函数
    fp32 getRightStickX()
    {
        return applyStickDeadZone(m_controls.rightStickX);
    }
    fp32 getRightStickY()
    {
        return applyStickDeadZone(m_controls.rightStickY);
    }
    fp32 getLeftStickX()
    {
        return applyStickDeadZone(m_controls.leftStickX);
    }
    fp32 getLeftStickY()
    {
        return applyStickDeadZone(m_controls.leftStickY);
    }
};

struct VT13OriginalRxData {
    uint8_t sof1;
    uint8_t sof2;
    uint64_t Channel_0 : 11;  // 右摇杆水平
    uint64_t Channel_1 : 11;  // 右摇杆垂直
    uint64_t Channel_2 : 11;  // 左摇杆垂直
    uint64_t Channel_3 : 11;  // 左摇杆水平
    uint64_t Mode_Switch : 2; // 档位切换 C:0 N:1 S:2
    uint64_t Pause : 1;       // 暂停键
    uint64_t Fn_1 : 1;        // 自定义按键(左)
    uint64_t Fn_2 : 1;        // 自定义按键(右)
    uint64_t Wheel : 11;      // 拨轮
    uint64_t Trigger : 1;     // 扳机键
    int16_t Mouse_X;
    int16_t Mouse_Y;
    int16_t Mouse_Z;
    uint8_t Mouse_Left : 2;
    uint8_t Mouse_Right : 2;
    uint8_t Mouse_Middle : 2;
    uint16_t Keyboard_Key;
    uint16_t crc16;
} __attribute__((packed));

/**
 * @brief 大疆VT13图传遥控器类，用于解码图传模块配套的遥控器数据
 * @note 使用前需确保receiveRxDataFromISR方法在对应UART接收中断服务函数中被调用
 * @note 该遥控器使用的UART通常与裁判系统图传链路共用，回调中依次调用VT13和Referee的接收函数即可
 */
class VT13RemoteControl : public FramedRemoteControl<VT13OriginalRxData>
{
public:
    // VT13图传遥控器帧常量定义
    static constexpr uint8_t FRAME_SIZE = 21;
    static constexpr uint8_t SOF_1      = 0xA9;
    static constexpr uint8_t SOF_2      = 0x53;

    using VT13OriginalRxData = ::VT13OriginalRxData;

private:
    static_assert(sizeof(VT13OriginalRxData) == FRAME_SIZE, "VT13 frame layout");
    struct Controls {
        // 摇杆和拨轮解码数据
        fp32 rightStickX{};
        fp32 rightStickY{};
        fp32 leftStickX{};
        fp32 leftStickY{};
        fp32 scrollWheel{};
        // 档位开关
        SwitchStatus3Pos modeSwitchStatus = SwitchStatus3Pos::SWITCH_ERROR;
        SwitchEvent3Pos modeSwitchEvent = SwitchEvent3Pos::SWITCH_NO_CHANGE;
        // 按键状态
        KeyStatus pauseKeyStatus = KeyStatus::KEY_ERROR;
        KeyEvent pauseKeyEvent = KeyEvent::KEY_NO_CHANGE;
        KeyStatus fn1KeyStatus = KeyStatus::KEY_ERROR;
        KeyEvent fn1KeyEvent = KeyEvent::KEY_NO_CHANGE;
        KeyStatus fn2KeyStatus = KeyStatus::KEY_ERROR;
        KeyEvent fn2KeyEvent = KeyEvent::KEY_NO_CHANGE;
        KeyStatus triggerKeyStatus = KeyStatus::KEY_ERROR;
        KeyEvent triggerKeyEvent = KeyEvent::KEY_NO_CHANGE;
        // 鼠标数据
        fp32 mouseXSpeed{};
        fp32 mouseYSpeed{};
        fp32 mouseWheelSpeed{};
        KeyStatus mouseLeftKeyStatus = KeyStatus::KEY_ERROR;
        KeyEvent mouseLeftKeyEvent = KeyEvent::KEY_NO_CHANGE;
        KeyStatus mouseRightKeyStatus = KeyStatus::KEY_ERROR;
        KeyEvent mouseRightKeyEvent = KeyEvent::KEY_NO_CHANGE;
        KeyStatus mouseMiddleKeyStatus = KeyStatus::KEY_ERROR;
        KeyEvent mouseMiddleKeyEvent = KeyEvent::KEY_NO_CHANGE;
        // 键盘按键
        Keyboard keyboard{};
    } m_controls;

    void clearControls() override { m_controls = Controls{}; }
    void applyFrame(const VT13OriginalRxData &frame) override;
    FrameStatus checkFrame(const VT13OriginalRxData &frame) const override;

public:
    VT13RemoteControl(fp32 stickDeadZone = 0.0f);

    fp32 getRightStickX()
    {
        return applyStickDeadZone(m_controls.rightStickX);
    }
    fp32 getRightStickY()
    {
        return applyStickDeadZone(m_controls.rightStickY);
    }
    fp32 getLeftStickX()
    {
        return applyStickDeadZone(m_controls.leftStickX);
    }
    fp32 getLeftStickY()
    {
        return applyStickDeadZone(m_controls.leftStickY);
    }
    fp32 getScrollWheel()
    {
        return m_controls.scrollWheel;
    }
    SwitchStatus3Pos getModeSwitchStatus()
    {
        return m_controls.modeSwitchStatus;
    }
    SwitchEvent3Pos getModeSwitchEvent()
    {
        return m_controls.modeSwitchEvent;
    }
    KeyStatus getPauseKeyStatus()
    {
        return m_controls.pauseKeyStatus;
    }
    KeyEvent getPauseKeyEvent()
    {
        return m_controls.pauseKeyEvent;
    }
    KeyStatus getFn1KeyStatus()
    {
        return m_controls.fn1KeyStatus;
    }
    KeyEvent getFn1KeyEvent()
    {
        return m_controls.fn1KeyEvent;
    }
    KeyStatus getFn2KeyStatus()
    {
        return m_controls.fn2KeyStatus;
    }
    KeyEvent getFn2KeyEvent()
    {
        return m_controls.fn2KeyEvent;
    }
    KeyStatus getTriggerKeyStatus()
    {
        return m_controls.triggerKeyStatus;
    }
    KeyEvent getTriggerKeyEvent()
    {
        return m_controls.triggerKeyEvent;
    }
    fp32 getMouseX()
    {
        return m_controls.mouseXSpeed;
    }
    fp32 getMouseY()
    {
        return m_controls.mouseYSpeed;
    }
    fp32 getMouseWheel()
    {
        return m_controls.mouseWheelSpeed;
    }
    KeyStatus getMouseLeftKeyStatus()
    {
        return m_controls.mouseLeftKeyStatus;
    }
    KeyEvent getMouseLeftKeyEvent()
    {
        return m_controls.mouseLeftKeyEvent;
    }
    KeyStatus getMouseRightKeyStatus()
    {
        return m_controls.mouseRightKeyStatus;
    }
    KeyEvent getMouseRightKeyEvent()
    {
        return m_controls.mouseRightKeyEvent;
    }
    KeyStatus getMouseMiddleKeyStatus()
    {
        return m_controls.mouseMiddleKeyStatus;
    }
    KeyEvent getMouseMiddleKeyEvent()
    {
        return m_controls.mouseMiddleKeyEvent;
    }
    KeyStatus getKeyboardKeyStatus(KeyboardKeyIndex keyIndex)
    {
        return m_controls.keyboard[static_cast<uint8_t>(keyIndex)].status;
    }
    KeyEvent getKeyboardKeyEvent(KeyboardKeyIndex keyIndex)
    {
        return m_controls.keyboard[static_cast<uint8_t>(keyIndex)].event;
    }

private:
    static SwitchStatus3Pos mapModeSwitch(uint8_t raw); // 档位原始值到SwitchStatus3Pos的映射
};

/* Exported constants --------------------------------------------------------*/

/* Exported macro ------------------------------------------------------------*/

/* Exported functions prototypes ---------------------------------------------*/

/* Defines -------------------------------------------------------------------*/
