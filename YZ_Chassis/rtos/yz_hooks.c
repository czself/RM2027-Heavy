#include "FreeRTOS.h"
#include "task.h"

extern void HAL_IncTick(void);
extern void xPortSysTickHandler(void);

void SysTick_Handler(void)
{
    /* HAL_Init 之后、内核启动之前，晶振与 BMI088 的启动延时也需要时基。 */
    HAL_IncTick();
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
        xPortSysTickHandler();
}

void vApplicationGetIdleTaskMemory(StaticTask_t **tcb, StackType_t **stack, uint32_t *words)
{
    static StaticTask_t idle_tcb;
    static StackType_t idle_stack[configMINIMAL_STACK_SIZE];
    *tcb = &idle_tcb;
    *stack = idle_stack;
    *words = configMINIMAL_STACK_SIZE;
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    yz_panic(4);
}
