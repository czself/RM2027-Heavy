#ifndef YZ_HOST_IO_HAL_H
#define YZ_HOST_IO_HAL_H
/* Only the USART DMA / bxCAN boundary used by board/drive/yz_io.c. */
#include <stdint.h>
#include <stddef.h>

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
typedef struct { uint32_t TSR; } CAN_TypeDef;
typedef struct {
    CAN_TypeDef *Instance;
    struct { uint32_t Mode; } Init;
} CAN_HandleTypeDef;
typedef struct { uint32_t StdId, IDE, RTR, DLC; } CAN_TxHeaderTypeDef;
typedef struct { unsigned State, half_interrupt; } DMA_HandleTypeDef;
typedef struct {
    DMA_HandleTypeDef *hdmarx;
    unsigned RxState;
    struct { unsigned BaudRate, WordLength, StopBits, Parity, Mode; } Init;
} UART_HandleTypeDef;

enum {
    CAN_MODE_NORMAL = 0, CAN_MODE_SILENT = 1, CAN_ID_STD = 0, CAN_RTR_DATA = 0,
    CAN_TX_MAILBOX0 = 1, CAN_TX_MAILBOX1 = 2, CAN_TX_MAILBOX2 = 4,
    CAN_TSR_TXOK0 = 2, CAN_TSR_TXOK1 = 512, CAN_TSR_TXOK2 = 131072,
    UART_WORDLENGTH_9B = 9, UART_PARITY_EVEN = 2, UART_MODE_RX = 1,
    UART_STOPBITS_2 = 2, HAL_UART_RXEVENT_HT = 1, HAL_UART_STATE_READY = 1,
    HAL_DMA_STATE_READY = 1, DMA_IT_HT = 1
};
#if defined(YZ_QEMU_M4)
static inline uint32_t __get_PRIMASK(void)
{
    uint32_t value;
    __asm volatile("mrs %0, primask" : "=r"(value) :: "memory");
    return value;
}
static inline void __disable_irq(void) { __asm volatile("cpsid i" ::: "memory"); }
static inline void __set_PRIMASK(uint32_t mask)
{
    __asm volatile("msr primask, %0" :: "r"(mask) : "memory");
}
#else
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t mask) { (void)mask; }
#endif
#define __HAL_DMA_DISABLE_IT(dma, bit) ((dma)->half_interrupt &= ~(unsigned)(bit))
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
unsigned HAL_UARTEx_GetRxEventType(const UART_HandleTypeDef *);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *, uint16_t);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *, const CAN_TxHeaderTypeDef *,
                                       const uint8_t *, uint32_t *);
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *, uint32_t);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *);
uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef *, uint32_t);
#endif
