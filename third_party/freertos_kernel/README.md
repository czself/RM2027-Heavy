# FreeRTOS Kernel V10.3.1

来自 RM2027 步兵工程 `c-board/third_party/freertos_kernel/Source`，对应仓库提交 `978924f8dd6b68eca74f63fce0f41e71b9fd11aa`。版本号可在 [task.h](include/task.h) 的 `tskKERNEL_VERSION_NUMBER` 核对。源码和 [MIT 许可](LICENSE) 按原样保留。

只编译 `tasks.c`、`queue.c`、`list.c` 和 [GCC Cortex-M4F 端口](portable/GCC/ARM_CM4F/port.c)。未引入堆管理器、软件定时器任务或 CMSIS-RTOS 包装层。需要的内核头文件一并保留。

项目设置集中在 [FreeRTOSConfig.h](../../YZ_Chassis/rtos/FreeRTOSConfig.h)，启动、中断和静态任务见 [R5 架构](../../YZ_Chassis/RTOS.md)。替换内核时要一起核对端口、异常向量、静态分配接口和中断优先级，随后运行镜像检查与 M4 调度测试。
