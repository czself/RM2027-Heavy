# R5 四轮底盘 · FreeRTOS

RoboMaster C 板 F407IGH6，ET08 遥控，四个 M3508，板载 BMI088。先看 [控制参数](yz_tuning.h)、[实车标定](board/yz_calibration.h) 和 [任务入口](rtos/yz_runtime.c)。本版已通过离线验证，实际中断负载、轮地响应和 IMU 安装方向待上板核验。

```sh
# 从仓库根目录运行，只编译和检查文件
pio run -e cboard_yz_rtos
python3 -B YZ_Chassis/tests/rtos/check_image.py
```

输出在 `.pio/build/cboard_yz_rtos/firmware.bin`，链接起点为 `0x08000000`。无参数 `pio run` 仍选静默监听。R3、R4、整车标定和键鼠构建保持原来入口。R5 不启用 CAN2、达妙、上阶或功率估算。四轮电流限幅仍有效。

## 数据怎么走

```mermaid
flowchart LR
    CAN["CAN1 RX0 中断"] -->|32 帧 FIFO| D["drive 任务"]
    RC["ET08 / USART3 DMA"] -->|遥控快照| D
    I["imu 任务 / SPI1"] -->|最新样本| D
    D --> A["应用层检查与提交"]
    A --> M["运动状态机与航向环"]
    M --> W["麦轮解算与逐轮串级"]
    W --> G["复查遥控与反馈"]
    G --> O["CAN1 0x200"]
    D -->|只读快照| L["diag 任务"]
    L --> U["USART1 中断发送"]
```

只有 `drive` 写运动状态、编码器、PID 和电机发送邮箱。中断只接收反馈和遥控、记录 IMU 边沿或推进串口发送。IMU 任务负责取样，融合和航向计算在同一拍的运动控制内完成。诊断拿到的是副本，串口忙时允许丢日志。

| 任务 | 优先级 | 计划周期 | 静态栈 | 负责 |
| --- | --- | --- | --- | --- |
| `drive` | 3 | 1 ms 服务，4 ms 运算 | 1,280 字 | 接收、检查、计算、提交 |
| `imu` | 2 | 4 ms，启动错开 2 ms | 512 字 | 检查新样本，读取 BMI088，发布一份结果 |
| `diag` | 1 | 20 ms 快照，约 200 ms 汇总 | 896 字 | 格式化诊断，发往 USART1 |
| 内核空闲任务 | 0 | 无就绪任务时 | 192 字 | 空闲调度 |

一个栈字为 4 字节。内核 tick 为 1 kHz。任务、队列和空闲任务均使用静态内存。调度时间已过时跳过积压的周期。四轮按实测时间差更新，禁止补发过期电流。

## 顺着代码读

| 关注点 | 入口 | 修改边界 |
| --- | --- | --- |
| 启动、外设、时钟 | [yz_f407.c](board/rtos/yz_f407.c) · [yz_clock.h](board/yz_clock.h) | 先完成依赖 HAL 毫秒延时的初始化，再创建内核对象。调度启动后由控制任务打开 CAN 接收 |
| 中断与内核 | [yz_interrupts.c](board/rtos/yz_interrupts.c) · [yz_hooks.c](rtos/yz_hooks.c) · [FreeRTOSConfig.h](rtos/FreeRTOSConfig.h) | R5 单独链接异常向量实现，SVC 和 PendSV 进入 M4F 端口，SysTick 始终维护 HAL，启动调度后再推进内核 |
| 调度和通信 | [yz_runtime.c](rtos/yz_runtime.c) | 只在这里创建任务和队列。接收逐帧入队，IMU 和诊断队列各保留最新一份数据 |
| 控制流程 | [yz_control.c](app/yz_control.c) | `receive` 保留中断时间戳，`poll` 维护在途帧，`step` 计算一次，`commit` 复核后提交 |
| 驾驶与融合 | [yz_radio.c](motion/yz_radio.c) · [yz_motion.c](motion/yz_motion.c) · [yz_imu.c](motion/yz_imu.c) | 摇杆和拨杆、解锁与行驶状态、加速度斜坡、相对航向保持和主动转向 |
| 单轮闭环 | [yz_can.c](yz_can.c) · [yz_cascade.c](yz_cascade.c) · [yz_chassis.c](yz_chassis.c) | 编码器展开、轮轴角度 P 外环、转子速度 PI 内环和电流限幅 |
| 打包、发送、遥控 DMA | [yz_frames.c](motion/yz_frames.c) · [yz_io.c](board/drive/yz_io.c) | 仅允许 CAN1 标准数据帧 `0x200`，8 字节，四路电流。提交邮箱前检查反馈和遥控 |
| 诊断 | [yz_report.c](app/yz_report.c) | 修改遥测格式时保持控制路径无格式化、无等待串口 |
| 内核来源 | [FreeRTOS Kernel V10.3.1](../third_party/freertos_kernel/README.md) | 工程配置和业务代码均在内核目录外 |

F407 使用 4 位抢占优先级。CAN1 RX0 与 PC5 为 5，USART3 和接收 DMA 为 6，USART1 为 9，SysTick 和 PendSV 为 15。只有 CAN1 RX0 向内核队列提交数据。它用 `xQueueSendFromISR`，数值优先级不能小于 5。控制任务定时读队列，单个中断最多取三帧。只收 `0x201` 至 `0x204`，中途越限不会被紧接着的正常反馈覆盖。

## 调参和查问题

- **车速、加速度、轮环、航向环** 在 [yz_tuning.h](yz_tuning.h)。表内轮序为右前 1、左前 2、左后 3、右后 4。SC 下、中、上分别给定 0.18、0.36、0.60 m/s，转向为 0.40、0.80、1.20 rad/s。
- **实车方向、IMU 朝向和关节参数** 在 [yz_calibration.h](board/yz_calibration.h)。[yz_settings.c](board/drive/yz_settings.c) 绑定本版四轮配置。断电拨动履带下段靠近后腿时，左侧 5 号位置码减小，右侧 6 号增大。还需实测带动力转向和停机、后腿零偏、行程及承重阈值。
- **反馈阈值** 在 [yz_chassis.h](yz_chassis.h)。SA 下拨、遥控失联、持续缺轮、反馈越限等仍会撤销驱动。IMU 缺样时撤销航向修正，轮环与遥控继续运行。原有操作和校准见[驾驶说明](README.md#四轮独立驾驶)与 [IMU 说明](IMU.md)。
- **计时和故障** 可从 USART1 以 115200 8N1 查看 `YZ rtos`、`YZ imu=` 和 `YZ axis=`。调试器读数仅用于观测。驾驶期间避免暂停处理器。

| 读数 | 用途 |
| --- | --- |
| `yz_standalone_status` | 保留前 19 个调试字，新增控制拍数、接收错误和 IMU 模式。四轮新鲜反馈齐全时 `wheel_mask=0xf` |
| `yz_runtime_status.services / cycles / late_ms` | 服务次数、运动控制次数和累计错过的毫秒数。稳定一秒约增加 1,000 次服务和 250 次控制 |
| `worst_cycles / max_rx_depth / rx_overruns` | 单次控制服务最大周期数、队列采样深度峰值和接收错误累计值。168 MHz 时周期数除以 168 得到微秒，含该段内中断时间 |
| `imu_reads / imu_errors / report_drops` | 有效采样、无效采样和串口未接收的报告数。串口忙不会推迟电机控制 |
| `control_free_words / imu_free_words / report_free_words` | 各任务历史最少剩余栈字数，首次汇总后才有意义。实板需重新核验 |
| `yz_panic_code` | 1 配置，2 CAN 启动，3 调度器返回，4 栈溢出，5 HAL，6～10 处理器异常。内核断言记为 65536 加行号 |

## 离线复测

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure
ctest --test-dir build -R '^rtos_' -V
```

[主机对照](tests/rtos/control.c) 每拍比较 R4 算法链与 R5 应用层的四轮电流。另测时间回绕、过期批次和诊断截断。主机仿真的上阶用独立虚拟标定。

[内核测试](tests/rtos/run_qemu.sh) 需要 `arm-none-eabi-gcc`、newlib、`qemu-system-arm`、Bash 和 `timeout`。CMake 检测到工具后注册 `rtos_cortex_m4`，也可单独执行 `bash YZ_Chassis/tests/rtos/run_qemu.sh`。QEMU 未加入 PATH 时给 CMake 传入 `-DYZ_QEMU_SYSTEM_ARM=/完整路径/qemu-system-arm`，直接执行脚本时用环境变量 `QEMU_SYSTEM_ARM`。

该测试在模拟 Cortex-M4 上运行实际内核、调度逻辑、遥控解码、控制和发送检查。MPS2-AN386 使用模拟中断与外设，不能替代实板时序或车身试验。[镜像检查](tests/rtos/check_image.py) 另用 ARM binutils 核对 F407 向量、内核符号和 ELF/BIN 一致性。
