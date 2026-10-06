# 云台 micro-ROS 接口

固件通过 USB CDC 连接 micro-ROS Agent，节点名为 `contact_node`。消息包位于 `GSRL/Dependence/microros_component/extra_packages/gary_msgs/`；上位机也需安装同一版本的 `gary_msgs`。修改消息定义后，须重新生成 micro-ROS 静态库。

## 订阅

| 话题 | 消息 | 处理 |
| --- | --- | --- |
| `/autoaim/target1` | `gary_msgs/msg/AutoAIM` | pitch/yaw 原值下发，`found=1`，`shoot_command==1` 时开火；每条指令更新完整控制快照。使用 best effort。 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 线速度按 Y、X、Z 顺序映射到控制数组，角速度按 X、Y、Z 映射；每条指令更新完整快照。 |
| `/use_hilly_pose` | `std_msgs/msg/Bool` | 只更新缓存，由下一条自瞄、速度或第三条策略消息带入控制快照。 |
| `/strategy_mode` | `std_msgs/msg/Int8` | 先更新缓存，每收到三条才主动更新控制快照。 |

控制任务仍保留 200 ms 指令超时保护。角度和速度只拒绝非有限数，不做单位换算或幅值限幅；使用前须确认上下位机单位和电机控制范围。

## 发布

| 话题 | 消息 | 当前固件数据 |
| --- | --- | --- |
| `/autoaim/status` | `gary_msgs/msg/AutoAIM` | 云台 pitch、yaw。 |
| `/small_yaw_quaternion` | `geometry_msgs/msg/QuaternionStamped` | IMU 四元数，frame 为 `small_yaw_quaternion`。 |
| `/joint_states` | `sensor_msgs/msg/JointState` | `yaw_joint`、`pitch_joint`，pitch 取负。 |
| `/big_yaw_joint_states` | `sensor_msgs/msg/JointState` | 大 yaw 和负 pitch，关节名称同上。 |
| `/shoot_data` | `gary_msgs/msg/ShootData` | 弹速；弹种和发射机构编号留默认值。 |
| `/referee/robot_status` | `gary_msgs/msg/RobotStatus` | 当前血量；`shooter_17mm_id1_cooling_rate` 暂承载可用热量，其余字段没有本板数据。 |
| `/referee/game_status` | `gary_msgs/msg/GameStatus` | 比赛阶段和剩余时间，其余字段没有本板数据。 |

另注册 `/referee/robot_hp`、`/referee/game_result`、`/referee/field_events`、`/referee/robot_buff`、`/referee/robot_position` 和 `/tf` 发布器。本板目前没有说明中对应的完整反馈，故不发送这些话题，不能把默认零值解释为有效数据。其他裁判消息中未填字段也保持默认值。状态、四元数、关节和弹速按任务周期 20 ms 更新；已有的两类裁判数据每 100 ms 发布一次。此频率由本固件任务决定，与附件中串口查询节点的触发方式不同。

## 生成与联调

先启动 Docker Desktop。生成工具会在已有 `libmicroros` 目录存在时跳过，所以更改消息包后，先将 `GSRL/Dependence/micro_ros_stm32cubemx_utils/microros_static_library_ide/libmicroros` 移到备份位置，再运行：

```powershell
./scripts/build_microros.ps1
cmake --preset Debug
cmake --build --preset Debug
python tests/microros/run_tests.py
```

主机安装 `gary_msgs` 后，可启动 Agent 并核对话题：

```sh
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200
ros2 topic list
ros2 topic echo /autoaim/status
```

构建和主机测试不能代替 USB、CAN、电机和超时行为的板上验证。

## SRAM 与 CCM 布局

STM32F407 的本工程布局包含 128 KiB SRAM 和 64 KiB CCM。消息数量增加后，
ROSIDL 生成的消息类型描述、回调表和类型描述初始化状态也会增加。
链接脚本将 `libmicroros.a` 中 `lib*__rosidl*.obj` 的 `.data` 放入 `.ccmram`，
将其 `.bss` 放入 `.ccmbss`（`NOLOAD`）。这只改变类型支持对象的位置，
不改变话题、消息容量或 FreeRTOS 堆大小。

`Reset_Handler` 在 C/C++ 静态构造之前开启 CCM 时钟、从 Flash 复制 `.ccmram`，
并清零 `.ccmbss`。FreeRTOS 堆、任务栈、USB 收发缓冲区和 micro-ROS 会话传输缓冲区
仍留在 SRAM。CCM 不适合 DMA 访问，不能把上述缓冲区直接搬入 CCM。
硬件总线边界见 [ST AN4031 架构图](https://www.st.com/resource/en/application_note/an4031-using-the-stm32f2-stm32f4-and-stm32f7-series-dma-controller-stmicroelectronics.pdf)。
链接脚本的归档对象匹配语法见 [GNU ld 文档](https://sourceware.org/binutils/docs/ld/Input-Section-Basics.html)。

内存回归检查需要新编译的 ELF，独立于已有的 C/C++ 主机测试：

```powershell
cmake --preset Debug
cmake --build --preset Debug
python -m pip install --target build/ram-validation-deps -r tests/memory/requirements.txt
$env:PYTHONPATH = (Join-Path (Get-Location) 'build/ram-validation-deps')
python tests/memory/check_firmware_layout.py build/Debug/GMStdRobotLib.elf
```

检查会验证 CCM 节类型及范围、SRAM 堆/栈边界和通信缓冲区地址，
并将 SRAM/CCM 预填为非零值后执行 ELF 中的复位代码，验证数据复制、清零及 CCM 时钟开启。
仿真在静态构造入口停止，不代表 FreeRTOS 调度、实板启动或 USB 通信已经验证。
修改消息、静态库或链接脚本后应重新构建并执行检查；CubeMX 重新生成链接脚本或启动文件时，
需要保留这些 CCM 布局与初始化改动。
