# RM2027_Heavy

RoboMaster 2027 重装机器人双 DM-MC02 工程。板1负责底盘，板2负责 Pitch 与上装，三路经典 CAN 使用 1 Mbit/s，两板 CAN3 直连。FreeRTOS 的 `defaultTask` 已接管板级轮询，USART1 使用中断发送诊断。正式双板固件保持电机运动与加热 PWM 关闭。板1独立持续驱动专项已实车起步。

## 单 DAP 烧录与通信映射

烧录入口沿用步兵工程的单板调用形式，`formal` 使用 `mc02_board1`，`chassis-speed` 使用 `mc02_chassis_speed`。两者都只更新板1扇区0，板2不更新。实车专项完成后恢复 `formal`。

```bash
./flash single check --profile formal
./flash single --profile formal
./flash single check --profile chassis-speed
./flash single --profile chassis-speed
```

SWD 默认使用 2000 kHz。日常烧录省略 `--speed`，显式指定的值会覆盖默认值。连接失败时可用 `./flash single probe --speed 50` 低速检查 SWD 和芯片 UID，跳过编译、停核、复位与擦写。

若板1仍运行旧 A/B 槽应用，`update` 会核对旧槽头及向量，完整备份并校验扇区0后迁移为直连应用。此步替换旧引导，旧 A/B 槽正文及板2保持原样，流程见[旧槽迁移说明](Flashing_Methods/双MC02构建与烧录说明.md#旧-ab-槽迁移为直连应用)。

通信按步兵工程的板级入口、通信服务、底层收发分层，并使用 H723 FDCAN/UART 驱动适配。板1 CAN1 接四麦轮，CAN2 接履带与后腿，CAN3 接板2。板2 CAN1 接摩擦轮，CAN2 接上装机构，CAN3 接板1。接口见 [双板通信](Connection/双MC02板间通信结构、接口与实现说明.md) 和 [三路 CAN 与串口收发](Data_Transmit/三路CAN收发、USART1发送与UART5接收结构、接口与实现说明.md)。

**[双 MC02 参数配置手册](整车参数配置手册.md)**　[时钟与时基](整车参数配置手册.md#base) · [CAN](整车参数配置手册.md#can) · [串口与 DMA](整车参数配置手册.md#uart) · [IMU 与加热](整车参数配置手册.md#imu) · [FreeRTOS](整车参数配置手册.md#rtos) · [NVIC](整车参数配置手册.md#nvic)

**快速入口**　[整车入口 Faimly.c](Applcation/Faimly.c) · [整车总览](V1整车工程结构、数据流与维护指南.md) · [应用层](应用层说明.md) · [逻辑层](逻辑层说明.md) · [自封装基础层](自封装基础层说明.md) · [系统基础层](系统基础层说明.md) · [IMU 采集](BaseLibrary/Imu.md) · [恒温控制](BaseLibrary/Temperature_Hold.md) · [通用 PID 组件](BaseLibrary/Pid.md) · [当前状态与下一步](当前工程进度情况.md#handoff) · [工程问题记录](工程问题记录.md) · [双板通信模块](Connection/双MC02板间通信结构、接口与实现说明.md) · [CubeIDE 维护](STM32CubeIDE自动生成目录与维护说明.md) · [构建与烧录](Flashing_Methods/双MC02构建与烧录说明.md)

## 工程结构

整车结构按应用层、逻辑层、自封装基础层和系统基础层划分。各层职责、数据流和接口入口见 [V1 整车总览](V1整车工程结构、数据流与维护指南.md)，README 只保留导航，不复制分层接口表。

```text
RM2027_Heavy/
├── Core/                         CubeIDE 生成的外设、启动和 main
├── Drivers/                      STM32H7 HAL 与 CMSIS
├── Middlewares/                  FreeRTOS 内核和 CMSIS_V2 接口
├── 整车参数配置手册.md            引脚、硬件与软件参数及配置流程
├── Data_Transmit/                FDCAN 与串口收发、设备帧路由和编解码
├── RC_Control_Computation/       板1遥控解码、状态与超时保护
├── Wheel_kinematics/             重装四麦轮正逆解与转子 rpm 换算
├── Applcation/Faimly.c           正式双板整车入口
├── Extern/classic/               底盘接口、速度逻辑和调参头文件
├── Extern/Gimbal/                云台模块目录
├── Extern/Shoot/                 发射模块目录
├── BoardSupport/IMU/             板载 BMI088 的 SPI 适配与 TIM3 服务
├── Connection/                  双板入口、协议、CAN3 服务、配置与诊断
├── Flashing_Methods/             构建产物、板角色与烧录边界说明
├── BaseLibrary/                  通用 PID 与 IMU 算法和接口
├── Test/Chassis_Speed/           板1底盘持续驱动固件及 Python/ 实车面板
├── Test/Readonly/Chassis_Readonly/        板1四麦轮只读固件
├── Test/Readonly/Imu_Readonly/            板1 IMU 只读固件
├── Test/Remote_Control/          独立的浏览器键鼠输入检查页面
├── HOST_BACK_TEST/               九个模块的主机回归用例、测试桩与报告工具
├── trash_can/                    已确认完成的专项测试归档，当前为空
├── boards/                       PlatformIO MC02 板卡定义
├── scripts/Python/               构建与检查脚本
├── RM2027_Heavy.ioc              外设、时基与 FreeRTOS 配置
└── platformio.ini               板1、板2同源构建环境
```

仅建立已有实现需要的模块。电机驱动、底盘、龙门架、腿部和发射控制将在对应阶段接入。

## 模块导航

| 修改内容 | 源码和说明 |
| --- | --- |
| FreeRTOS 板级任务 | [freertos.c](Core/Src/freertos.c) · [调试变量与故障码](整车参数配置手册.md#runtime) · [任务主机回归](HOST_BACK_TEST/RTOS/FreeRTOS板级任务与异常处理主机回归说明.md) |
| 初始化与板角色 | [Faimly.c](Applcation/Faimly.c)、[Board_Config.h](Connection/Board_Config.h)、[接口说明](Connection/双MC02板间通信结构、接口与实现说明.md#统一初始化与调度) |
| 板1遥控输入 | [ET08 解码与串口字段](RC_Control_Computation/遥控器接收与解码结构、接口与实现说明.md) · [UART5 接收驱动](Data_Transmit/Uart5_Receive.c) · [遥控主机回归](HOST_BACK_TEST/Remote_Control/遥控接收与失控保护主机回归说明.md) |
| CAN 与串口收发 | [Mc02CanBus.c](Data_Transmit/Mc02CanBus.c)、[通信接口](Data_Transmit/三路CAN收发、USART1发送与UART5接收结构、接口与实现说明.md) |
| 四麦轮解算 | [重装四麦轮运动解算说明](Wheel_kinematics/重装四麦轮运动解算结构、接口与实现说明.md) |
| 电机帧路由与编解码 | [Mc02CanProtocol.c](Data_Transmit/Mc02CanProtocol.c) |
| CAN3 会话与许可 | [Two_Board.c](Connection/Two_Board.c)、[协议说明](Connection/双MC02板间通信结构、接口与实现说明.md#接收超时与状态读取) |
| CAN3 板级任务服务 | [Two_Board_Service.c](Connection/Two_Board_Service.c) |
| 串口诊断字段 | [Board_Diagnostics.c](Connection/Board_Diagnostics.c)、[字段说明](Connection/双MC02板间通信结构、接口与实现说明.md#串口诊断实现) |
| 板1四麦轮台架联检 | [只读反馈、串口字段与轮向验收](Test/Readonly/Chassis_Readonly/板1四麦轮只读联检结构、接口与实现说明.md)，环境 `mc02_chassis_readonly` |
| 板1四轮速度环 | [电脑持续驱动与实车验收流程](Test/Chassis_Speed/板1四麦轮速度闭环与电脑持续驱动说明.md)，环境 `mc02_chassis_speed` |
| 板1正式 IMU | [身份、温度、恒温计算与串口判读](BoardSupport/IMU/板1BMI088测温与恒温控制结构、接口与实现说明.md)，默认只计算，实际加热开关在 [Board_Config.h](Connection/Board_Config.h) |
| 板1 IMU 温度联检 | [BMI088 身份与温度只读联检](Test/Readonly/Imu_Readonly/板1BMI088身份与温度只读联检.md)，环境 `mc02_imu_readonly`，加热保持关闭 |
| 板1 IMU 恒温仿真 | [温控算法与保护测试](HOST_BACK_TEST/Imu_Heater/板1IMU恒温控制与保护仿真.md)，仅在电脑上运行 |
| CAN 收发与恢复 | [三路 CAN 主机回归与回放说明](HOST_BACK_TEST/Can_Bus/三路CAN收发与板间链路主机回归说明.md)，覆盖板1和板2 |
| 回归测试 | `python3 HOST_BACK_TEST/Python/host_regression.py` 查看执行过程，[专项测试指南](HOST_BACK_TEST/模块测试编译与接手说明.md) · [刷新网站回归图表](HOST_BACK_TEST/模块测试编译与接手说明.md#刷新网站回归图表) |

## 板卡与总线

| 板卡 | CAN1 | CAN2 | CAN3 |
| --- | --- | --- | --- |
| 板1，底盘 | 四麦轮 M3508，ID1–4 | 达妙履带与后腿，ID1–4，拨盘 ID5 预留 | 接板2 CAN3 |
| 板2，上装 | 双摩擦轮，左 ID1、右 ID2 | 三龙门架、Pitch、自锁 | 接板1 CAN3 |

板2设备口仍须实接核对，Pitch 型号和协议模式尚未实测确认。

## 构建

在本目录执行，命令均不烧录。

```bash
bash HOST_BACK_TEST/Dual_Board/Python/run_host_tests.sh
pio run -e mc02_board1 -e mc02_board2
bash scripts/Python/build_cubeide.sh
```

| 构建工具 | 板1底盘 | 板2上装 |
| --- | --- | --- |
| PlatformIO | `mc02_board1` | `mc02_board2` |
| CubeIDE 1.19.0 | `Debug` | `Release` |

沿用现有板角色映射。选择 CubeIDE 配置时同时确认板角色，Debug 与 Release 在本项目中分别对应不同板卡。

日常构建由 PlatformIO 解析 `platformio/ststm32`。本机默认选用 ST STM32 20.1.0 和 ARM GCC 7.2.1。运行下面的命令会先执行主机回归，再构建板1、板2、四轮只读、四轮速度和 IMU 只读专项。

```bash
bash scripts/Python/check.sh
```

## 当前边界

- 2026-12-27 完成 FreeRTOS 接入。主机回归和六份固件构建通过，RTOS 版本尚未上板。先检查任务计数、栈和堆余量，再测双板握手及串口输出。
- 板1独立专项 `mc02_chassis_speed` 当前源码为 `SPEED5`。速度目标 0.420 m/s（约 1028 转子 rpm），起步斜坡 0.28 m/s²，前馈 450 raw、起步助力 350 raw，每轮电流上限 6000 raw（约 7.32 A）。该专项使用 USART1 下箭头抬腿32°、上箭头收腿，腿动作期间四麦轮保持底盘控制；后腿到位保持时，CAN2 履带 ID2/ID1 才按前后分量共同驱动，并按斜向/旋转分量差速。当前履带欠压排查档为 1.5 rad/s、4.5 N·m。后腿控制只在该测试环境编译，双后腿为板1 CAN2 ID4/ID3，后腿限矩 20 N·m。参数边界与调节流程见[底盘速度与起步参数调整指南](Test/Chassis_Speed/底盘速度与起步参数调整指南.md)。W/S 前后、A/D 平移、Q/E 原地旋转支持组合输入，斜向可继续叠加旋转。SPEED5 的上下箭头动作帧、CAN2 履带使能流程及联动限矩已更新，见[板1速度持续驱动说明](Test/Chassis_Speed/板1四麦轮速度闭环与电脑持续驱动说明.md)。
- 板1正式固件已接入 ET08 + RF206S 的 UART5 接收和标准 SBUS 解码。当前 PD2、100000、8E2、Circular DMA。USART1 每 500 ms 打印 `RC`，满 200 ms 无好帧即离线。实际极性、通道与失控行为待实测。
- CAN1、CAN2 帧过滤与入队保留，逐轴只读采集和显示尚未完成。
- 正式固件仅交换 CAN3 心跳。板2准备位保持零，板1不发动作许可申请。
- 单 DAP 烧录命令已接入工程入口，实板烧录结果以当次 `build/board1-flash-*` 记录为准。
