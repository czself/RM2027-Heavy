#ifndef YZ_FREERTOS_CONFIG_H
#define YZ_FREERTOS_CONFIG_H

#include <stdint.h>

extern uint32_t SystemCoreClock;
void yz_panic(uint32_t code) __attribute__((noreturn));

#define configCPU_CLOCK_HZ                      SystemCoreClock
#define configTICK_RATE_HZ                      1000u
#define configUSE_PREEMPTION                    1
#define configMAX_PRIORITIES                    4
#define configMINIMAL_STACK_SIZE                192u
#define configMAX_TASK_NAME_LEN                 12
#define configUSE_16_BIT_TICKS                  0
#define configSUPPORT_STATIC_ALLOCATION          1
#define configSUPPORT_DYNAMIC_ALLOCATION         0
#define configUSE_PORT_OPTIMISED_TASK_SELECTION  1
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configUSE_TIMERS                        0
#define configUSE_CO_ROUTINES                   0
#define configUSE_MUTEXES                       0
#define configUSE_TASK_NOTIFICATIONS            0
#define configQUEUE_REGISTRY_SIZE               0
#define INCLUDE_vTaskDelayUntil                 1
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_uxTaskGetStackHighWaterMark     1

/* 优先级均为抢占位。只有数值不小于 5 的中断可调用 FromISR。 */
#ifndef YZ_NVIC_BITS
#define YZ_NVIC_BITS 4
#endif
#define configPRIO_BITS                         YZ_NVIC_BITS
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5u
#define configKERNEL_INTERRUPT_PRIORITY         (((1u << configPRIO_BITS)-1u) << (8-configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY    (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8-configPRIO_BITS))
#define configASSERT(x) do { if (!(x)) yz_panic(0x10000u + __LINE__); } while (0)

/* 裸汇编入口直接占用异常向量。SysTick 由应用与 HAL 共享。 */
#define vPortSVCHandler SVC_Handler
#define xPortPendSVHandler PendSV_Handler
#endif
