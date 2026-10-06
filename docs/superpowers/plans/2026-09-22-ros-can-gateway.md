# 双 C 板 micro-ROS CAN/USB 网关实施计划

目标：A 发布 `/gsrl/can/beep` UInt32；B 的 ROS 订阅回调触发 100 ms 鸣叫。
两板均为 micro-ROS 客户端，Windows 运行 Python USB/UDP 网关和 Jazzy Agent。

用户已确认采用 B 板兼任 CAN↔USB 网关的方案。本次在当前工作区实施，保留已有改动。

## 协议和任务边界

- 两个通道：0=A、1=B。XRCE 使用 packet 模式，MTU=512；消息边界不能丢失。
- CAN1 标准 ID：A→B=0x700，B→A=0x701。带 CRC 的完整数据包转义封装后分片为最多 8 字节的 CAN 帧。
- USB 使用相同封装：0x7e 分隔，0x7d 转义，内容为版本、通道、长度、小端序 CRC16/CCITT-FALSE 和 XRCE 数据。
- 独立网关任务拥有发送缓冲；CAN ISR 只组包和入队，不调用 ROS、USB 发送或延时。
- A/B 使用不同 XRCE client key；Windows 为每个通道建立独立 UDP socket，连接同一个 Agent。
- B 订阅回调只记录鸣叫事件，应用任务执行 PWM；无原始 CAN 帧到蜂鸣器的旁路。

## 实施与验证

1. `Task/inc/ros_can_wire.hpp` 与 `tools/ros_can_gateway.py`：编解码、CRC、长度限制、断包恢复；主机测试覆盖二进制转义、坏 CRC、超长包、分片、双通道路由。
2. `Task/src/tsk_ros_can.cpp`：有界静态队列、packet transport、CAN/USB 网关、Publisher/Subscriber 和蜂鸣器。新增 RosCanPub/RosCanSub presets；同步 CMake 选择和 client key。两角色 ARM 完整链接。
3. `Task/ROS_CAN_TEST.md`：Windows 安装 pyserial、Docker Agent、网关启动、双板接线、烧录和计数器。回归现有主机测试和 Debug。

验收边界：编译/主机测试可在本机完成；实际 USB 枚举、CAN 物理收发、Agent 发现、ROS 订阅和鸣叫必须在连接两板后验证，不以编译代替。
