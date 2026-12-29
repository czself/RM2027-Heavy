/** @file test_rtos.c
 *  @brief 直接运行生成的默认任务和异常钩子，模拟任务创建、节拍回绕与故障停机。
 */
#include <setjmp.h>
#include "../Host_Trace/HostTrace.h"
#include "../../Core/Src/freertos.c" /* 读取文件内的调试量，不向固件额外暴露测试接口。 */

static jmp_buf stop;                /*!< 由当前用例保存，模拟停机时恢复。 */
static osKernelState_t kernel;      /*!< 模拟内核状态。 */
static osThreadFunc_t entry;        /*!< 保存任务创建时实际传入的入口。 */
static uint32_t tick, polls, waits; /*!< 模拟节拍、轮询与延时次数。 */
static unsigned rejectTask;         /*!< 非零时模拟任务创建失败。 */


/** @brief 将真实的故障停机替换为主机测试的受控退出。 */
void Error_Handler(void)
{
  longjmp(stop, 1);
}


/** @brief 返回当前用例设置的内核状态。 */
osKernelState_t osKernelGetState(void)
{
  return kernel;
}


/** @brief 检查入口 func、参数 arg 与任务属性 attr，模拟失败时返回空句柄。 */
osThreadId_t osThreadNew(osThreadFunc_t func, void *arg, const osThreadAttr_t *attr)
{
  HOST_ASSERT(func == StartDefaultTask && arg == NULL);
  HOST_ASSERT(attr && attr->stack_size == 4096U && attr->priority == osPriorityNormal);
  HOST_ASSERT(attr->stack_mem == NULL && attr->cb_mem == NULL);
  entry = func;
  return rejectTask ? NULL : &entry;
}


/** @brief 返回可跨过 32 位回绕点的模拟内核节拍。 */
uint32_t osKernelGetTickCount(void)
{
  return tick;
}


/** @brief 按实际进入次数计数，检查任务循环未跳过阻塞。 */
void HeavyBoard_Poll(void)
{
  ++polls;
  if (polls != waits + 1U) HOST_ASSERT(polls == waits + 1U);
}


/** @brief 模拟每轮阻塞一个节拍，跨过一秒后注入延时失败。 */
osStatus_t osDelay(uint32_t ticks)
{
  ++waits;
  if (ticks != 1U || polls != waits) HOST_ASSERT(ticks == 1U && polls == waits);
  if (waits == 1000U)
  {
    HOST_ASSERT(boardStackFreeWords == 0U && heapFreeMinBytes == 0U);
  }
  tick++;
  return waits == 1001U ? osError : osOK;
}


/** @brief 查询当前任务的历史最小栈余量，返回模拟的 512 个字。 */
uint32_t uxTaskGetStackHighWaterMark(xTaskHandle task)
{
  HOST_ASSERT(task == NULL);
  return 512U;
}


/** @brief 返回模拟堆历史最小余量，单位为字节。 */
size_t xPortGetMinimumEverFreeHeapSize(void)
{
  return 6000U;
}


/** @brief 逐项检查启动条件、调度和异常路径，所有检查通过返回 0。 */
int main(void)
{
  HOST_STEP("内核未就绪时禁止创建板级任务");
  if (setjmp(stop) == 0)
  {
    MX_FREERTOS_Init();
    HOST_ASSERT(0); /* 创建条件不满足时必须进入 Error_Handler。 */
  }
  HOST_ASSERT(rtosFault == RTOS_FAULT_KERNEL && entry == NULL);

  HOST_STEP("任务创建失败时停机");
  kernel = osKernelReady;
  rejectTask = 1U;
  if (setjmp(stop) == 0)
  {
    MX_FREERTOS_Init();
    HOST_ASSERT(0); /* 创建条件不满足时必须进入 Error_Handler。 */
  }
  HOST_ASSERT(rtosFault == RTOS_FAULT_TASK && defaultTaskHandle == NULL);

  HOST_STEP("创建默认任务，跨节拍回绕检查轮询、栈和堆余量");
  rejectTask = 0U;
  rtosFault = RTOS_FAULT_NONE;
  MX_FREERTOS_Init();
  HOST_ASSERT(defaultTaskHandle && entry && configTICK_RATE_HZ == 1000U);
  kernel = osKernelRunning;
  tick = UINT32_MAX - 500U;
  if (setjmp(stop) == 0)
  {
    entry(NULL);
    HOST_ASSERT(0); /* 延时失败不可直接退出任务。 */
  }
  HOST_ASSERT(polls == 1001U && waits == polls && boardPollCount == polls);
  HOST_ASSERT(boardStackFreeWords == 512U && heapFreeMinBytes == 6000U);
  HOST_ASSERT(rtosFault == RTOS_FAULT_DELAY);

  HOST_STEP("栈溢出和堆分配失败分别留下对应故障码");
  if (setjmp(stop) == 0)
  {
    vApplicationStackOverflowHook(NULL, NULL);
    HOST_ASSERT(0); /* 故障钩子不可返回调度器。 */
  }
  HOST_ASSERT(rtosFault == RTOS_FAULT_STACK);
  if (setjmp(stop) == 0)
  {
    vApplicationMallocFailedHook();
    HOST_ASSERT(0); /* 故障钩子不可返回调度器。 */
  }
  HOST_ASSERT(rtosFault == RTOS_FAULT_HEAP);
  puts("ok RTOS task and hooks");
  return 0;
}
