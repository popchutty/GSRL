# LuDLC FreeRTOS/CAN 设计

## 目标

在 STM32F407、FreeRTOS 和经典 CAN 2.0 环境中接入官方 LuDLC 协议核心，让两块大疆 C 板可以建立可靠的点对点连接，按序发送最多 32 字节的通道消息，并在掉帧、坏帧或单板重启后恢复通信。

双板验收程序中，发送板每秒在通道 1 发送一个递增计数；接收板每交付一个新的完整消息就驱动蜂鸣器 100 ms。接收中断不能直接操作 PWM、等待或调用 LuDLC 用户回调。

## 上游依赖

- 使用 `avolkov-1221/ludlc` 的提交 `5c8c12f2f5cfdf5160422e896631c7b4f1711f75`，上游版本文件为 `0.99.0`。
- 依赖以源码形式保存在 `GSRL/Dependence/ludlc/`，保留上游 `LICENSE`、`VERSION` 和每个源文件的 SPDX 标识。
- 本项目选择上游双许可证中的 Apache-2.0。
- 不修改 LuDLC 逻辑状态机。STM32 支持通过新增 FreeRTOS 平台层和 CAN 传输层实现。

## 协议与 CAN 封装

LuDLC 逻辑包继续使用官方字段、三次握手、ACK/NAK、滑动窗口、TTL、保活和通道复用。配置保持 `8-bit ID`、`8-bit channel`、窗口 4、最大用户负载 32 字节、默认 TTL 4、1 秒 PING 和 3 秒连接看门狗。

经典 CAN 的单帧负载只有 8 字节。传输层使用官方 Appendix A 串行格式：`0x55` 作为 SOF/EOF、`0xaa` 作为 ESC、`0x20` 作为转义掩码，校验为 CRC-16/KERMIT。编码后的连续字节流依次切成最多 8 字节的 CAN 数据帧；接收端按到达顺序拼回字节流并交给官方串行解码器。

默认使用 CAN1 标准数据帧：A 到 B 为 `0x620`，B 到 A 为 `0x621`。扩展帧、远程帧、其他 ID、DLC 大于 8 或空数据均被拒绝。CAN 控制器自身负责单帧仲裁与链路校验；串行 CRC 检测应用队列丢帧和跨帧破坏，SOF 负责重新同步，LuDLC 的 NAK、PING 和看门狗负责重传或重连。

## FreeRTOS 运行模型

每个连接只有一个 LuDLC 工作任务。CAN RX ISR 只完成帧校验、ID 过滤、向静态流缓冲区写入最多 8 字节并通过任务通知唤醒工作任务。工作任务负责串行解码、`ludlc_receive()`、用户回调、`ludlc_get_packet_to_send()`、串行编码以及 `CAN_Send_Data_Wait()`。

平台层使用 FreeRTOS 静态互斥锁和静态软件定时器。定时器回调只设置 LuDLC 标志并通知工作任务，不调用 CAN HAL。时间戳由 FreeRTOS tick 转换为 64 位微秒。连接对象只允许在调度器启动后的任务上下文初始化和销毁；初始化期间允许一次 `pvPortMalloc()`，运行期间不再分配内存。

## GSRL 接口

新增 `LuDLCCAN` C++ 类：

```cpp
class LuDLCCAN {
public:
    using ReceiveCallback = void (*)(uint8_t channel, const uint8_t *data,
                                     size_t size, void *context);

    struct Config {
        CAN_HandleTypeDef *can;
        uint16_t transmitId;
        uint16_t receiveId;
        ReceiveCallback onReceive;
        void *context;
        uint32_t transmitTimeoutMs = 100U;
    };

    explicit LuDLCCAN(const Config &config);
    bool init();
    bool connect();
    bool isConnected() const;
    bool send(uint8_t channel, const void *data, size_t size,
              uint8_t ttl = LUDLC_DEFAULT_TTL);
    bool receiveFrameFromISR(const can_rx_message_t &message);
    void run();
};
```

`run()` 是工作任务入口并持续运行。通道 0 是 LuDLC 控制通道，`send()` 必须拒绝通道 0、空指针和超过 32 字节的负载。接收回调只在 LuDLC 工作任务中触发。

## 构建和示例

新增 `GSRL_ENABLE_LUDLC` CMake 选项。双板测试使用 `LudlcTx` 与 `LudlcRx` presets，并要求 `GSRL_ENABLE_MICROROS=OFF`，避免把 LuDLC 直连测试描述成 ROS 图通信。现有 `CanTx`、`CanRx`、USB CDC 和 micro-ROS 配置继续保留。

`LudlcTx` 每秒发送小端序 `uint32_t` 计数。`LudlcRx` 只在通道、长度和计数消息均有效时增加接收计数并登记一次蜂鸣事件；任务上下文逐个执行 100 ms 鸣叫和 50 ms 间隔。

## 验证边界

主机测试验证 CRC、串行转义、CAN 切片、ID/DLC 过滤、缓冲区溢出、握手、按序交付、坏帧恢复、漏帧重传和重连。ARM 构建分别验证 `Debug`、`LudlcTx` 和 `LudlcRx`。

主机测试和 ARM 链接不能证明物理 CAN、终端电阻、波特率或蜂鸣器硬件正常。最终硬件验收必须烧录两块板，连接共地、CANH、CANL 和总线两端的 120 欧终端电阻，再观察连接状态、发送/接收计数与一包一响行为。

## 非目标

- 本次不实现多节点 CAN 寻址；LuDLC 链路为点对点。
- 本次不让两个 micro-ROS 客户端直接形成 ROS 图；标准 micro-ROS 仍需要 Agent。
- 本次不改动 CubeMX 生成的 CAN 引脚和波特率配置。

