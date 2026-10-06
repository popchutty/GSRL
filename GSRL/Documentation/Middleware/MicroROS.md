# MicroROS 常驻服务

`Task/src/tsk_microros.cpp` 提供唯一共享实例 `gsrlMicroROS()`。启用
`GSRL_ENABLE_MICROROS` 后，`microROS_main` 常驻任务运行它；其他业务 Task
调用接口即可，不再自行循环调用 `spinOnce()`。

## 注册、发布和运行中切换

```cpp
#include "tsk_microros.h"
#include "mid_microros.hpp"
#include <std_msgs/msg/u_int32.h>

static std_msgs__msg__UInt32 counter{};

// 从业务 Task 调用，调度器及 microROS_main 必须已经启动。
bool setupROS(ByteStream &initialLink)
{
    auto &ros = gsrlMicroROS();
    return ros.addPublisher("/counter", counter,
               GSRL_MICROROS_MESSAGE(std_msgs, UInt32)) &&
           ros.bindTransport(initialLink, "controller");
}

bool publishCounter(uint32_t value)
{
    counter.data = value; // 此消息由一个业务 Task 独占修改
    return gsrlMicroROS().publish(counter);
}

bool switchLink(ByteStream &nextLink)
{
    return gsrlMicroROS().bindTransport(nextLink, "controller");
}
```

`bindTransport()` 可在运行中调用：销毁旧 ROS 实体、关闭旧链路、初始化新链路，
随后后台重新探测 Agent 并创建全部已注册实体。返回 `true` 表示绑定成功，
**不表示已经连接 Agent**；使用 `isConnected()` 检查连接。
切换保留注册和消息内容。`init()` 是 `bindTransport()` 的兼容入口。

`unbindTransport()` 关闭链路但保留注册；`deinit()` 同时释放已注册消息，
清空发布/订阅/服务列表。两者都不删除常驻任务，随后可以重新注册和绑定。
非法名称在断开前拒绝。新链路初始化失败时停在 `STOPPED`，不自动回滚旧链路；
旧字节流关闭失败则返回 `false` 并保留引用，应修复后重试解绑。
节点名最多 63 字节，命名空间最多 127 字节，内部复制保存。

## 通用传输接口

### CAN 接入

middleware 不提供 CAN 专用实现，也不认识 CAN 句柄。帧类链路使用
`FramedByteStream`：它按配置的逻辑帧 ID 筛选接收帧，将有效载荷按到达顺序恢复为
连续字节流，并把发送字节流按最大载荷自动分帧。应用只映射硬件帧字段并发送单帧。

```cpp
#include "mid_framed_byte_stream.hpp"

bool writeCanFrame(void *context, uint32_t frameId,
    const uint8_t *data, size_t size, uint32_t timeoutMs);

static FramedByteStream canStream({
    &hcan1, 0x700, 0x701, 8, writeCanFrame, 200
});

void can1RxCallback(can_rx_message_t *message)
{
    CAN_Standard_Data_Frame_View frame{};
    if (CAN_Parse_Standard_Data_Frame(message, &frame)) {
        // CAN 字段合法性由 Driver 检查；逻辑 ID 筛选和拼接由 middleware 完成。
        (void)canStream.receiveFrameFromISR(frame.id, frame.data, frame.length);
    }
}

// CAN_Init(&hcan1, can1RxCallback);
// gsrlMicroROS().bindTransport(canStream, "controller");
```

`Task/src/tsk_test.cpp` 给出一个“标准帧载荷顺序拼接”的完整示例，但这只是应用层
协议选择，不属于 middleware。对端网关必须实现相同的转换规则。

| 已有接口 | 使用方式 |
| --- | --- |
| `ByteStream`，如 `USBCDCDriver` | 直接绑定 |
| 同步输入输出 API | `CallbackByteStream`，提供 `context/read/write` |
| 帧式链路 | `FramedByteStream`，提供逻辑帧 ID、最大载荷和单帧发送函数 |
| 中断或任务接收回调 | `BufferedByteStream`，提供发送函数，接收时喂入缓冲 |

中间件不依赖 UART/CAN/USB 句柄，不需要增加链路类型判断。

### UART 同步 API 示例

下面的 UART 由 micro-ROS 独占，未启用 DMA/中断接收，不与 `UART_Init()`
同时使用。同一串口不能混入日志或其他协议。

```cpp
#include "mid_callback_byte_stream.hpp"
#include "usart.h"

static CallbackByteStream uart({
    &huart3,
    [](void *ctx, const uint8_t *data, size_t size, bool &error) -> size_t {
        const uint16_t count = size > UINT16_MAX ? UINT16_MAX : size;
        error = HAL_UART_Transmit(static_cast<UART_HandleTypeDef *>(ctx),
            const_cast<uint8_t *>(data), count, 100) != HAL_OK;
        return error ? 0 : count;
    },
    [](void *ctx, uint8_t *data, size_t size,
       uint32_t timeoutMs, bool &error) -> size_t {
        if (size == 0) { error = false; return 0; }
        const auto result = HAL_UART_Receive(
            static_cast<UART_HandleTypeDef *>(ctx), data, 1, timeoutMs);
        error = result != HAL_OK && result != HAL_TIMEOUT;
        return result == HAL_OK ? 1 : 0;
    }
});

// UART 硬件先由 CubeMX 初始化；随后在业务 Task 内调用：
// gsrlMicroROS().bindTransport(uart, "controller");
```

DMA 接收可使用下一节的缓冲方案。发送回调必须等待 DMA 完成，或在返回前
复制到驱动自己持有的发送缓冲；不能直接返回 `UART_Send_Data()` 启动 DMA
的结果并让 DMA 继续引用借用的缓冲。

### UART/CAN 等接收回调

```cpp
#include "mid_buffered_byte_stream.hpp"

// BSP 实现：返回实际已消费字节数，失败设置 error。
// 发送必须有超时，返回后不能再引用 data。
size_t sendBytes(void *context, const uint8_t *data, size_t size, bool &error);
extern void *linkContext;
BufferedByteStream link({linkContext, sendBytes});

void onReceiveIRQ(const uint8_t *data, size_t size)
{
    (void)link.receiveFromISR(data, size);
}
void onReceiveTask(const uint8_t *data, size_t size)
{
    (void)link.receive(data, size);
}
// gsrlMicroROS().bindTransport(link, "controller");
```

`BufferedByteStream` 提供 2048 字节有效接收容量，单生产者、单消费者。
接收中断优先级须能被 FreeRTOS 临界区屏蔽；不可让多个 IRQ/任务同时写入。
RX 回调只写缓冲，不能调用 `publish()` 或 `bindTransport()`。
溢出或传入空指针表示接收错误，错误保持到下次关闭后重新打开；关闭期间收到的
数据被丢弃，重开清除旧缓冲。硬件启动和接收回调注册由应用负责。

CAN 适配层须按 ID 过滤，将有效载荷按双方约定的协议恢复为有序字节流后再喂入。
发送侧负责分片、顺序、邮箱等待和超时；对端需要配套网关或 Agent 自定义传输。
不能直接把 `CAN_HandleTypeDef*` 绑定后与标准串口 Agent 通信。

USB 仍需在接收和发送完成回调中调用 `usb.receiveFromISR()` 和
`usb.transmitCompleteFromISR()`；常驻任务不接管 BSP 回调。

## 跨 Task 与生命周期

所有修改性 API 都通过容量为 8 的队列交给常驻任务，RCL/RMW、驱动开关和实体重建
由它独占执行，不要求预编译 RMW 开启多线程支持。入队最多等待 100 ms，满时返回
`false`。入队后等待执行完成才返回，保证借用的消息和参数仍有效；不得强制删除
等待中的调用 Task。这不是硬实时控制环的无阻塞 API，连接或可靠发布可能延长等待。

`publish()` 返回后可复用消息；失败返回 `false`，不缓存离线消息。一个发布消息
应只有一个写入者，或由应用用互斥锁保护“修改+发布”全过程。队列无法保护调用前
业务代码对同一消息的并发写入。

允许运行中新增 Publisher/Subscription/Service，会重建实体并短暂重连。
注册函数初始化消息，`deinit()` 释放消息；不要重复使用同一存储注册多个实体。
消息、topic/service 名称、回调 context 必须保持有效直到 `deinit()` 成功返回。
字节流对象须存活到成功切走或解绑；失败返回时仍应保留对象供清理重试。
订阅/服务消息由 worker 及回调访问，要传给业务 Task 时复制到业务队列。

订阅和服务回调运行在常驻任务内，须快速返回，可以直接 `publish()`；
回调内的绑定、解绑、注册和 `deinit()` 返回 `false`，避免销毁正在执行的执行器。
需要切换时通知业务 Task 处理。

只支持一个运行中的 `MicroROS` 实例，因为 custom transport 和 allocator 是全局状态。
实例及 worker 常驻，不支持运行中析构或删除任务。接口只用于正常 RTOS Task 上下文，
不能从 ISR、调度器启动前或挂起调度时调用。

`read/write` 返回实际处理字节数，可短读短写；读超时返回 `0` 且 `error=false`，
IO 错误设置 `error=true`。回调必须有界等待，`open/close` 应幂等。
连续字节流使用默认 `transportFraming=true`；关闭 framing 时，实现必须遵守
micro-XRCE-DDS 的完整数据包读写边界约定。

## 构建和测试

`Debug` preset 默认启用 micro-ROS，并使用工程内的官方 Jazzy 生成工具和产物。
首次构建前启动 Docker Desktop，然后生成匹配 STM32F407/M4F 硬浮点 ABI 的依赖：

```powershell
./scripts/build_microros.ps1
cmake --preset Debug
cmake --build --preset Debug
```

生成工具来自 `GSRL/Dependence/micro_ros_stm32cubemx_utils`，输出至其
`microros_static_library_ide/libmicroros` 目录。输出目录由上游 `.gitignore`
排除，可随时用脚本重新生成。若需使用外部库，仍可设置
`MICROROS_INCLUDE_DIR` 和 `MICROROS_LIBRARY`，或由父工程提供 `microros`
CMake target。CAN/LuDLC 双板测试可通过单独指定对应的 CMake cache 变量构建。

启用后编译 `Task/src/tsk_microros.cpp`
并创建常驻任务。任务栈初始设为 8192 字节，`.ioc` 同步为 2048 words；最终须通过
板上栈高水位和实际消息类型调整。关闭组件时不创建该任务。CubeMX 重新生成后
需保留任务创建处的条件编译。

```powershell
python tests/microros/run_tests.py
```

主机测试编译真实适配器、调度器和中间件，使用 RTOS/ROS 边界替身验证并发调用、
切换、重连和失败处理，不能替代真实库链接及 USB/UART/CAN 板上测试。
