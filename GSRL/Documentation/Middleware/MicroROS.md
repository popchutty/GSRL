# micro-ROS 集成说明

本工程通过 `Middleware`、`Driver` 与 `Task` 三层提供 micro-ROS(Agent 通信)能力，
应用层只面对 `MicroROS` 类和 `ByteStream` 抽象，不需要直接调用 rcl/rclc。

## 1 结构

| 位置 | 作用 |
| --- | --- |
| `GSRL/Middleware/Transport/inc/mid_byte_stream.hpp` | `ByteStream` 抽象接口(`init/open/close/read/write`) |
| `GSRL/Middleware/Transport/inc/mid_buffered_byte_stream.hpp` | 带中断安全收发缓冲的通用实现 |
| `GSRL/Middleware/Transport/inc/mid_framed_byte_stream.hpp` | 把硬件帧(如 CAN 帧)适配为字节流 |
| `GSRL/Middleware/Transport/inc/mid_callback_byte_stream.hpp` | 把已有的同步读写接口适配为字节流 |
| `GSRL/Middleware/MicroROS/inc/mid_microros.hpp` | 节点、执行器、Publisher/Subscription/Service 封装、断线重建 |
| `GSRL/Driver/inc/drv_usb_cdc.hpp` | USB CDC 字节流适配器(`USBCDCByteStream`) |
| `GSRL/Middleware/Transport/inc/mid_uart_byte_stream.hpp` | UART 字节流适配器(`UARTByteStream`，要求 RX/TX 均为普通 DMA) |
| `Task/src/tsk_microros.cpp` | 启动示例：绑定传输 + 发布 `/gsrl_demo`(`std_msgs/Int32`，1Hz) |

`MicroROS` 的所有 ROS 调用都由一个 worker 任务(`microROS_main` → `MicroROS::run()`)
串行执行。其它任务通过 worker 同步提交请求，中断只能调用 `requestPublishFromISR()`
这类无阻塞接口。

## 2 依赖与静态库

主仓库自带 [STM32F407 预编译包](../../Dependence/microros-stm32f407.tar.gz)，包含静态库、配套头文件、包版本及消息类型清单。递归克隆后直接执行 `cmake --preset Debug` 和 `cmake --build --preset Debug` 即可；CMake 自动解包，不需要 Docker。目标为 Cortex-M4、FPv4-SP-D16、hard-float ABI。

**仅在重新生成依赖时**使用保留的上游子模块和 Docker。在仓库根目录用 Bash 执行（Windows 可使用 WSL）。本工程使用 CMake/Ninja，而上游 IDE 构建器从 /project 下的 *.mk 提取编译参数。下面只挂载 IDE 工具目录和临时参数文件。更换 MCU 时，请同步调整 CPU、FPU 和浮点 ABI。

```bash
git submodule update --init --recursive
libdir="$PWD/GSRL/Dependence/micro_ros_stm32cubemx_utils/microros_static_library_ide"
(
  set -eu
  flags=$(mktemp)
  trap 'rm -f "$flags"' EXIT
  echo 'CFLAGS = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Os' > "$flags"
  docker run --rm -v "$libdir:/project/microros_static_library_ide" \
    -v "$flags:/project/target.mk:ro" -e MICROROS_LIBRARY_FOLDER=microros_static_library_ide \
    microros/micro_ros_static_library_builder:jazzy
  test -s "$libdir/libmicroros/libmicroros.a"
  test -f "$libdir/libmicroros/include/rcl/rcl.h"
)
```

重新生成后，可从子模块产物打包更新主仓库：

```bash
tar -czf GSRL/Dependence/microros-stm32f407.tar.gz -C "$libdir/libmicroros" libmicroros.a include built_packages available_ros2_types
```

也可用 `-DMICROROS_INCLUDE_DIR=` 和 `-DMICROROS_LIBRARY=` 指定一套匹配的头文件和静态库。

本地消息包放入 `$libdir/library_generation/extra_packages/`，远程包登记在该目录的 `extra_packages.repos`。`colcon.meta` 用于设置构建参数，不负责发现包。如果静态库已存在，生成脚本会直接退出；更新包或参数后，先把 `$libdir/libmicroros` 移到尚不存在的备份路径，再执行上述命令。构建后可在产物的 `available_ros2_types` 中核对消息类型。

## 3 构建开关

| CMake 变量 | 默认值 | 说明 |
| --- | --- | --- |
| `GSRL_ENABLE_MICROROS` | `OFF`(preset 中 `ON`) | 编译 `Middleware/MicroROS` 并链接 `libmicroros.a` |
| `MICROROS_INCLUDE_DIR` / `MICROROS_LIBRARY` | 主仓库预编译包 | 覆盖已有 micro-ROS 产物路径 |

`CMakePresets.json` 的 `Debug`/`Release` 默认开启 micro-ROS，不选择通信方式。示例将 USB CDC 字节流传给构造函数 `MicroROS microRos(usbStream)`；若改用 USART6，则传入生命周期覆盖连接期间的 `UARTByteStream demoStream(huart6)`。两者使用同一初始化接口，无需修改构建配置。

## 4 CubeMX 配置与驱动

在 `CubeMX_BSP/GMStdRobotLib.ioc` 的 FreeRTOS 配置中维护任务和堆大小。
CubeMX 生成任务栈、线程属性和创建代码。启用 micro-ROS 时，[堆布局适配层](../../Middleware/Config/freertos_heap.c)根据芯片选择存储区：STM32F407 使用 CCM RAM，未专门适配的芯片使用默认的 .bss 段。堆大小沿用 IOC 配置。应用层在 `Task/src/tsk_microros.cpp` 实现任务入口，初始化 RTC 并运行 micro-ROS。

USB 模式下，`USBCDCByteStream` 在启动设备前接入 CDC 接口表。接收回调先复制数据，
再调用原回调重新使能接收端点。发送完成回调通知等待的任务。
UART 模式下，适配器通过 `UART_RegisterEvents` 独占指定串口的 DMA 事件，关闭时解除注册。
其他串口可继续使用 `UART_Init`。UART 和 USB CDC 字节流均可在关闭 micro-ROS 时单独使用。
对于带帧 ID 和载荷的链路，可使用 `FramedByteStream` 按 ID 接收并拼接载荷，发送时按最大载荷长度拆帧。

## 5 使用要点

完整示例见 [tsk_microros.cpp](../../../Task/src/tsk_microros.cpp)。构造时仅保存字节流引用；任务入口调用 `microRos.run(updateDemo)`，此时才初始化传输，失败则延时重试。示例注册好发布者后，每秒尝试向 `/gsrl_demo` 发布固定整数 `42`。未连接时发布返回 `false`，示例跳过这次发送。

不要在启动 worker 的同一任务中先同步调用绑定或注册接口：worker 尚未启动时，同步接口会立即返回 `false`，不会排队等待。

- `changeOutput()`、`addPublisher()` 可在传给 `run()` 的周期函数中调用，也可由其他任务同步调用。
  传输绑定失败时应稍后重试。
- 编码/发送发生在 worker 任务内，`publish()` 是同步调用，不要在中断里使用。
- 数据在中断中采样时，只置标志并调用 `requestPublishFromISR()`，再在
  `setPublishCallback()` 回调中发布。
