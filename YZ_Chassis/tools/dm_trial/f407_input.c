/* 独立的 SA / DAP 输入记录镜像。直接复用驾驶版的接收回调和内部计数。 */
#define YZ_INPUT_ONLY 1
#include "board/drive/yz_io.c"
#include "stm32f4xx_it.h"
#include "board/yz_clock.h"

extern uint32_t _startzero, _endzero;
void run(void) __attribute__((noreturn));
__attribute__((used,section(".vectors")))
const uintptr_t vectors[100] = {
    0x2001fff8u, (uintptr_t)run, (uintptr_t)Error_Handler, (uintptr_t)Error_Handler,
    [15]=(uintptr_t)SysTick_Handler, [16+USART3_IRQn]=(uintptr_t)USART3_IRQHandler,
    [16+DMA1_Stream1_IRQn]=(uintptr_t)DMA1_Stream1_IRQHandler
};
typedef struct {
    uint32_t ms, sa, word, flags, breaks, age, bad;
    float forward, extend;
} Event;
typedef struct {
    uint32_t magic, input, finish, ms, count, can_fault, sa, flags;
    uint32_t rx, bad, lost, stamp, hw, good, status;
    Event history[750];
} Log;
_Static_assert(sizeof(Log)==27060, "SA capture format");
static volatile Log *const out=(void*)0x20010000u;
static YzMotion motion;

void Error_Handler(void)
{
    __disable_irq();
    out->magic=0xdead;
    for (;;) __NOP();
}

void run(void)
{
    __disable_irq();
    SCB->VTOR=0x20000000u;
    SCB->CPACR|=15u<<20;
    __DSB();
    __ISB();
    const uint32_t mask=RCC_APB1RSTR_CAN1RST|RCC_APB1RSTR_CAN2RST;
    RCC->APB1RSTR|=mask;
    for (volatile uint32_t *q=&_startzero;q<&_endzero;q++) *q=0;
    for (unsigned i=0;i<sizeof(Log)/4;i++) ((volatile uint32_t *)out)[i]=0;
    __enable_irq();
    HAL_Init();
    yz_clock_init();
    if (!yz_io_init()) Error_Handler();
    motion.core.cfg.groups=YZ_ALL;
    yz_io_report(&motion);
    out->magic=0x53414645;
    uint32_t prevkeys=0, next=HAL_GetTick(), prev=0xffffffffu, oldsa=100;
    while (!out->finish && HAL_GetTick()<30000) {
        if (HAL_GetTick()<next) continue;
        next=HAL_GetTick()+4;
        YzRadio r;
        yz_dap.input=out->input;
        yz_io_read(&r);
        yz_io_report(&motion);
        out->can_fault|=(RCC->APB1ENR&mask)|((RCC->APB1RSTR&mask)^mask);
        if (out->can_fault) Error_Handler();
        uint32_t flags=r.valid+2*r.enabled+4*r.proceed+8*r.mode+32*r.height;
        out->ms=HAL_GetTick();
        out->sa=(yz_dap.status>>20)&3;
        out->flags=flags;
        out->rx=live.good;
        out->bad=live.bad;
        out->lost=live.lost;
        out->stamp=live.stamp_ms;
        out->hw=live.enabled+2*live.valid+4*live.proceed;
        out->good=r.good;
        out->status=yz_dap.status;
        if (out->sa!=oldsa || flags!=prev || prevkeys!=(yz_dap.input&4095u)) {
            if (out->count>=750) Error_Handler();
            out->history[out->count++]=(Event){out->ms,out->sa,yz_dap.input,flags,
                r.breaks,out->ms-r.stamp_ms,r.bad,r.forward,r.extend};
            prevkeys=yz_dap.input&4095u;
            prev=flags;
            oldsa=out->sa;
        }
    }
    __disable_irq();
    out->input=yz_dap.input=0;
    out->magic=0x53544f50;
    for (;;) __NOP();
}
