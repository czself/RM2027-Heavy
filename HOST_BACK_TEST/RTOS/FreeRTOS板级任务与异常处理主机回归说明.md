# FreeRTOS 板级任务与异常处理主机回归说明

## 一、目录结构与调用逻辑

本专项检查启动时能否创建板级任务、运行中是否每轮让出 CPU，以及遇到异常时会写入哪个故障码。测试直接编译工程的 [freertos.c](../../Core/Src/freertos.c)，电脑负责提供模拟时钟、任务句柄和内存读数。

| 文件 | 分工 |
| --- | --- |
| [run_host_tests.sh](Python/run_host_tests.sh) | 用本机 C 编译器构建并运行测试，退出时清理临时目录 |
| [test_rtos.c](test_rtos.c) | 载入任务源码，模拟内核调用，核对轮询次数、余量采样和停机原因 |
| [host/FreeRTOS.h](host/FreeRTOS.h)、[host/task.h](host/task.h)、[host/main.h](host/main.h) | 引入工程的 FreeRTOS 配置，声明测试需要的任务、堆与错误处理接口 |

在工程根目录运行 `bash HOST_BACK_TEST/RTOS/Python/run_host_tests.sh` 可单独复查。运行 `python3 HOST_BACK_TEST/Python/host_regression.py` 后打开 `build/主机回归测试过程.html`，选择 `RTOS` 回放四个步骤。

```mermaid
flowchart TD
    T[主机设置内核状态] --> I[MX_FREERTOS_Init]
    I --> C[osThreadNew 保存实际任务入口]
    C --> R[测试调用 StartDefaultTask]
    R --> P[模拟 HeavyBoard_Poll 只计数]
    P --> M[到期查询栈和堆]
    M --> W[模拟 osDelay]
    W -->|推进一拍| P
    W -->|第 1001 次返回错误| E[记录故障并调用 Error_Handler]
    E --> F[返回当前用例，核对故障码]
```

## 二、函数接口、作用与参数

| 函数 | 参数与返回值 | 本专项检查什么 |
| --- | --- | --- |
| `MX_FREERTOS_Init()`、`osKernelGetState()` | 初始化无参、无返回值。状态查询返回当前模拟内核状态 | 内核就绪后才允许创建任务 |
| `osThreadNew(func, arg, attr)` | 入口指针、任务参数、属性指针。成功返回模拟句柄，注入失败时返回空指针 | 入口为 `StartDefaultTask`，参数为空，Normal 优先级，动态分配 4096 字节栈 |
| `StartDefaultTask(argument)`、`HeavyBoard_Poll()` | 任务参数为空。每轮调用无参、无返回值的轮询函数 | 一轮轮询对应一次任务延时 |
| `osKernelGetTickCount()`、`osDelay(ticks)` | 前者返回 32 位节拍数，后者接收等待拍数并返回状态 | 每轮延时 1 tick，时标回绕后仍按秒采样 |
| `uxTaskGetStackHighWaterMark(task)` | 空指针表示当前任务，返回模拟最小剩余栈字数 | 按 32 位字记录 512 |
| `xPortGetMinimumEverFreeHeapSize()` | 无参，返回模拟堆的历史最小剩余字节数 | 按字节记录 6000 |
| `vApplicationStackOverflowHook(xTask, pcTaskName)`、`vApplicationMallocFailedHook()` | 前者接收任务句柄和名称，测试传空指针。后者无参。两个钩子均进入停机路径 | 栈溢出为 3，堆分配失败为 4 |
| `Error_Handler()` | 无参，固件中停机，主机中跳回当前用例 | 允许检查故障码并继续下一个场景 |

## 三、各接口的实现

1. **内核未就绪**　测试先保存返回位置，调用 `MX_FREERTOS_Init()`。`osKernelGetState()` 返回未就绪状态，检查 `rtosFault` 为 1 且没有注册任务入口。
2. **创建失败**　把内核设为就绪，让 `osThreadNew()` 核对属性后返回空句柄。检查故障码为 2。这里模拟的是空句柄返回，堆分配失败钩子另测。
3. **正常运行、计数回绕与延时失败**　从 `UINT32_MAX - 500` 开始计时。每轮先调用 `HeavyBoard_Poll()`，再检查时间，最后调用 `osDelay(1U)`。前 1000 次延时开始前最多只过去 999 tick，两项余量仍为 0。第 1001 轮先采样，再让延时返回 `osError`，核对轮询次数、两个模拟值和故障码 5。
4. **栈溢出和堆分配失败**　分别调用两个钩子。主机的 `Error_Handler()` 用 `longjmp` 跳回本次测试设置的返回位置，读取故障码，避免电脑陷入固件的停机循环。

本专项不启动 MCU 调度器。真实中断响应、运行周期和最小内存余量按[参数手册的上板步骤](../../整车参数配置手册.md#runtime)核对。CAN3 和串口数据另由 [Dual_Board](../Dual_Board/Python/run_host_tests.sh) 与 [Can_Bus](../Can_Bus/三路CAN收发与板间链路主机回归说明.md) 检查。
