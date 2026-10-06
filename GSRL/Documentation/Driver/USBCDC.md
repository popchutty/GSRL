# USB CDC Driver

`USBCDCDriver` 是一个实现 middleware `ByteStream` 接口的 USB CDC 字节流 Driver，负责：

- RX 环形缓冲；
- 接收溢出检测；
- 异步 TX 完成等待和超时；
- FreeRTOS 临界区和 ISR/任务间内存同步；
- 当前工程 CubeMX USB CDC 的默认初始化。

默认使用不需要配置：

```cpp
#include "drv_usb_cdc.hpp"

USBCDCDriver usbCDCDriver;
usbCDCDriver.init();
```

默认实现内部使用 `CDC_Transmit_FS`、`HAL_GetTick`、`vTaskDelay` 和 `MX_USB_DEVICE_Init`。USB CDC 的缓冲容量和默认发送超时是 Driver 类的私有常量，不需要放入 Middleware 参数文件。

若使用其他 USB BSP，可在构造时传入 `USBCDCDriver::Config`：

```cpp
USBCDCDriver::Config config;
config.transmit = boardUSBTransmit;
config.millis = boardMillis;
config.delay = boardDelay;
config.context = &boardUSB;
config.writeTimeoutMs = 100U;

USBCDCDriver usbCDCDriver{config};
```

CubeMX 收发回调转交给 Driver 对象：

```cpp
usbCDCDriver.receiveFromISR(data, length);
usbCDCDriver.transmitCompleteFromISR();
```

`USBCDCDriver` 本身不依赖 micro-ROS，可以直接被其他使用字节流的模块复用。

## 当前工程的 micro-ROS 接入

启用 `GSRL_ENABLE_MICROROS` 后，`Task/src/tsk_test.cpp` 使用 USB CDC
连接 micro-ROS，启用默认 XRCE-DDS stream framing。USB 初始化由
`USBCDCDriver::init()` 完成，不需要在任务中重复调用 `MX_USB_DEVICE_Init()`。
`CubeMX_BSP/Src/usbd_cdc_if.c` 的接收和发送完成回调通过
`gsrlMicroROSUSBReceive()`、`gsrlMicroROSUSBTransmitComplete()` 转交给同一个驱动实例。

为保持现有上位机订阅兼容，节点名仍为 `gsrl_can1_example`，话题仍为
`/gsrl/can1/counter`，每秒发布一次 `std_msgs/msg/UInt32`。
这些名称中的 `can1` 是保留的历史名称；ROS 数据已不再使用 CAN1 的
`0x700` / `0x701` 帧。上位机应使用 micro-ROS Agent 的 serial 传输连接
板载 USB CDC 枚举出的串口。

默认 Debug 配置关闭 micro-ROS。实际使用时，需要提供与目标 MCU 和 ROS
发行版匹配的真实 micro-ROS 头文件及静态库，例如将以下路径替换为本机路径：

```powershell
cmake --preset Debug -DGSRL_ENABLE_MICROROS=ON -DMICROROS_INCLUDE_DIR="C:/path/to/microros_include" -DMICROROS_LIBRARY="C:/path/to/libmicroros.a"
cmake --build --preset Debug
```

`python tests/microros/run_tests.py` 包含 USB 回调转交、接收端点重新启用顺序、
未枚举/断开时发送失败和发送忙状态的主机测试。主机测试不替代板端枚举、
Agent 连接、话题接收和拔插重连验证。
