/** @file fdcan.h @brief 仅主机回归优先包含此文件，沿用本工程 HAL 帧头、句柄和事件编码。 */
#ifndef HOST_FDCAN_H
#define HOST_FDCAN_H  /*!< 防止重复包含主机 FDCAN 适配层。 */
#include "stm32h7xx_hal.h"
#include <stdbool.h>

extern DWT_Type hostDwt;
extern CoreDebug_Type hostDebug;
extern uint32_t hostPrimask;

#undef CoreDebug
#undef DWT
#define CoreDebug (&hostDebug)  /*!< 调试模块寄存器位于电脑内存中。 */
#define DWT (&hostDwt)  /*!< 测试主动推进 CYCCNT，单位为内核周期。 */
#define __get_PRIMASK() (hostPrimask)  /*!< 读取模拟中断屏蔽位。 */
#define __set_PRIMASK(mask) (hostPrimask = (mask))  /*!< 恢复进入临界区前的屏蔽位。 */
#define __disable_irq() (hostPrimask = 1U)  /*!< 记录屏蔽状态，主机按单线程调度。 */
#define __DMB() ((void)0)  /*!< 单线程不执行 ARM 数据存储屏障指令。 */
#define __DSB() ((void)0)  /*!< 单线程不执行 ARM 数据同步屏障指令。 */
#define __ISB() ((void)0)  /*!< 单线程不执行 ARM 指令同步屏障指令。 */
#undef __HAL_FDCAN_CLEAR_FLAG
#define __HAL_FDCAN_CLEAR_FLAG(h, flag) ((h)->Instance->IR &= ~(flag))  /*!< 在普通内存中模拟中断标志写 1 清除。 */

#define HOST_FIFO0_SIZE 16U  /*!< 对应 Core/Src/fdcan.c 每路 FIFO0 的硬件元素数。 */

/** @brief 每个硬件接收槽位只保存一个帧头和经典 CAN 的 8 字节数据区。 */
typedef struct {
  FDCAN_RxHeaderTypeDef header;
  uint8_t data[8];
} HostRxSlot;

/** @brief 模拟单路控制器的 FIFO0 和待取发送事件，软件排队、校验和超时由正式驱动处理。 */
typedef struct {
  FDCAN_HandleTypeDef handle;  /*!< 首成员，HAL 桩由其地址找到本端口。 */
  FDCAN_GlobalTypeDef regs;  /*!< 驱动从 IR 和 PSR 读取错误标志。 */
  bool failStart, failNotify;  /*!< 分别模拟启动失败和中断通知配置失败。 */
  HostRxSlot fifo[HOST_FIFO0_SIZE];
  unsigned readIndex, fill;  /*!< 硬件 FIFO0 队首下标、当前待读帧数。 */
  bool failRead;  /*!< 模拟一次读失败，原帧留在 FIFO0。 */
  FDCAN_TxHeaderTypeDef tx;
  uint8_t txData[8];  /*!< 最近一次成功提交的帧快照。 */
  bool failWrite;  /*!< 模拟硬件发送队列拒绝新帧。 */
  FDCAN_TxEventFifoTypeDef event;
  bool eventReady;  /*!< 本端口有一个未取走的 TX Event。 */
  unsigned aborts;  /*!< HAL 收到的中止申请次数。 */
} HostCanPort;
#endif
