# STM32CubeIDE 自动生成目录与维护说明

## 工程入口

CubeIDE 项目名为 `RM2027_Heavy`，打开本目录的 `.project`，外设配置保存在 `RM2027_Heavy.ioc`。已删除的 `RM2027_MC02` 不再作为源码或构建依赖。

## 文件职责

| 文件或目录 | 维护方式 |
| --- | --- |
| `RM2027_Heavy.ioc` | CubeMX 外设、引脚、时钟、DMA 和 NVIC 配置 |
| `Core/Src/main.c` | 保留生成结构，仅在 USER CODE 区调用应用 |
| `Core/Src/freertos.c` | 生成任务属性和入口，在 USER CODE 区检查任务创建、运行板级服务和处理异常 |
| `Middlewares/` | CubeMX 配套 FreeRTOS 内核、CMSIS_V2、GCC 移植层与 heap_4 |
| `Core/Src/fdcan.c`、`usart.c`、`dma.c` | 采用已确认的 CubeMX 生成配置 |
| `Connection/Board_Config.h` | 自有板角色和服务周期配置 |
| `Connection/`、`Data_Transmit/`、`Extern/`、`Wheel_kinematics/` | 自有模块，分别列入两种工具的构建入口 |
| `RC_Control_Computation/` | 板1遥控解码，配合 `Data_Transmit/Uart5_Receive.c` 使用 |
| `Drivers/`、链接脚本、启动文件 | 保留 H723 配套版本，不从 C 板复制覆盖 |

## 再生成维护

逐项配置见[双 MC02 参数配置手册](整车参数配置手册.md)。保留 Keep User Code，重新生成后逐项核对。

1. `main.c` 的 `USER CODE Includes` 包含 `HeavyBoard.h`，`USER CODE 2` 调用 `HeavyBoard_Init(&hfdcan1, &hfdcan2, &hfdcan3)`。调度器意外返回时，`USER CODE 3` 进入 `Error_Handler()`。
2. `freertos.c` 保留 `Includes`、`PTD`、`Variables`、`Init`、`RTOS_THREADS`、`StartDefaultTask` 和异常钩子区 `4`、`5`。应用任务仅有 `defaultTask`，由它调用 `HeavyBoard_Poll()` 并等待一个节拍。
3. 核对 TIM6_DAC 抢占优先级 4、HAL 时基回调和内核的 SysTick 入口。USART1 的 NVIC 和 `USART1_IRQHandler` 由 [Uart1_Buffer.c](Data_Transmit/Uart1_Buffer.c) 提供，保持 .ioc 中 USART1 全局中断未勾选。若以后移交给生成代码，先统一入口。
4. 对照 [任务与构建检查](整车参数配置手册.md#runtime) 核对内核源文件、移植层及堆实现。新增目录同步检查 `.cproject` 和 `platformio.ini` 的源文件与包含路径。

两套 CubeIDE 配置均包含 `Connection`、`Data_Transmit`、`Extern` 的源目录及头文件路径，构建路径使用项目变量。Eclipse `.cproject` 的 fileVersion 处理指令需要保留。

## 板角色

| CubeIDE 配置 | PlatformIO 环境 | 宏 |
| --- | --- | --- |
| Debug | mc02_board1 | `MC02_DUAL_BOARD=1`、`MC02_BOARD_ROLE=1` |
| Release | mc02_board2 | `MC02_DUAL_BOARD=1`、`MC02_BOARD_ROLE=2` |

本轮沿用既有映射，两个配置对应不同物理板。`Board_Config.h` 会拒绝缺失或非法的角色值。

## 新增目录后 CubeIDE 找不到头文件

如果 `LowerBoard.c` 报 `RC_Control.h: No such file or directory`，先确认 [RC_Control.h](RC_Control_Computation/RC_Control.h) 存在。外部修改 `.cproject` 后，已打开的 CubeIDE 可能仍按旧配置生成编译命令。下方脚本使用独立工作区，构建成功后仍需让当前窗口重新读取工程。

1. 保存源码，在 Project Explorer 选中 `RM2027_Heavy`，按 `F5` 刷新。右键选择 `Close Project`，再右键选择 `Open Project`。
2. 右键工程，选择 `Build Configurations → Set Active → Debug`。在 `Project → Clean…` 中只清理本工程，再执行 `Build Project`。
3. 在 Console 中确认编译 `LowerBoard.c` 的命令包含 `-I../RC_Control_Computation`。这项决定编译器能否找到头文件。
4. 在 `Debug/objects.list` 中确认有 `RC_Control_Computation/` 下的 `DT7.o`、`ET08.o`、`RC_Control.o` 和 `Data_Transmit/Uart5_Receive.o`。这四项决定板1链接时能否用到相应实现。板2的 `Release/objects.list` 应排除这四项。

若打开工程后仍缺路径，重启 CubeIDE 并核对 Debug 配置下的 `.cproject`。编译器包含路径应有 `../RC_Control_Computation`，源目录应有 `sourcePath` 条目 `RC_Control_Computation`。手改 `Debug/` 下的 `.mk` 会在下一次生成时被覆盖。

## 验证

```bash
bash scripts/Python/build_cubeide.sh
bash scripts/Python/check.sh
```

CubeIDE 脚本使用独立临时工作区，并实际构建 Debug 与 Release。PlatformIO 默认使用本机解析到的 STM32 平台。构建日志的 `PLATFORM` 行记录本次实际版本。

板1 Debug 加入 `RC_Control_Computation` 源目录和头文件路径。板2 Release 不加入该源目录，并在 `Data_Transmit` 下排除 `Uart5_Receive.c`。重新生成后检查两个构建配置，保留 UART5 和 DMA1 Stream1 的 HAL 中断分发，应用回调仅由 [Uart5_Receive.c](Data_Transmit/Uart5_Receive.c) 定义。

检查 `huart5.hdmarx` 已绑定，`hdma_uart5_rx.Init.Mode` 当前为 `DMA_CIRCULAR`。板1正式 ELF 的循环接收区 `buffer` 和兼容普通模式的 `normalDma` 应在 `0x24000000` 起始的 RAM_D1 内，地址为 32 字节的整数倍。驱动在开启 D-Cache 时对各自独占的缓存行做失效处理，仍需实板验证。
