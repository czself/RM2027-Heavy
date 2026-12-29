#ifndef RC_DMA_TEST_HAL_H
#define RC_DMA_TEST_HAL_H  /*!< 防止重复包含测试桩。 */

#include <stdbool.h>
#include <stdint.h>

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
typedef enum { HAL_UART_STATE_READY, HAL_UART_STATE_BUSY_RX } HAL_UART_StateTypeDef;
typedef enum { HAL_DMA_STATE_READY, HAL_DMA_STATE_BUSY, HAL_DMA_STATE_ABORT } HAL_DMA_StateTypeDef;
typedef enum { HAL_UART_RXEVENT_TC, HAL_UART_RXEVENT_HT, HAL_UART_RXEVENT_IDLE } HAL_UART_RxEventTypeTypeDef;

#define UART5 5U  /*!< 模拟串口编号。 */
#define DMA_PERIPH_TO_MEMORY 0U  /*!< 从外设搬到内存。 */
#define DMA_MDATAALIGN_BYTE 0U  /*!< 内存按字节写。 */
#define DMA_PDATAALIGN_BYTE 0U  /*!< 外设按字节读。 */
#define DMA_MINC_ENABLE 1U  /*!< 内存地址递增。 */
#define RESET 0U  /*!< 清除标志。 */
#define DMA_NORMAL 0U  /*!< 普通模式。 */
#define DMA_CIRCULAR 1U  /*!< 循环模式。 */
#define DMA_IT_HT 4U  /*!< 半满中断。 */
#define UART_WORDLENGTH_9B 9U  /*!< 含校验位共九位。 */
#define UART_STOPBITS_1 1U  /*!< 一个停止位。 */
#define UART_STOPBITS_2 2U  /*!< 两个停止位。 */
#define UART_PARITY_EVEN 2U  /*!< 偶校验。 */
#define UART_MODE_RX 1U  /*!< 只接收。 */

typedef struct
{
  struct { uint32_t Mode, Direction, MemDataAlignment, PeriphDataAlignment, MemInc; } Init;
  HAL_DMA_StateTypeDef State;
  uint16_t Remaining;
  bool TcPending, HalfEnabled;
} DMA_HandleTypeDef;

typedef struct
{
  unsigned Instance;
  DMA_HandleTypeDef *hdmarx;
  struct { uint32_t BaudRate, WordLength, StopBits, Parity, Mode; } Init;
  HAL_UART_StateTypeDef RxState;
  HAL_UART_RxEventTypeTypeDef Event;
} UART_HandleTypeDef;

#define __HAL_DMA_GET_TC_FLAG_INDEX(dma) 1U  /*!< 模拟全满标志索引。 */
#define __HAL_DMA_GET_FLAG(dma, flag) ((dma)->TcPending ? (flag) : 0U)  /*!< 读取未处理的全满标志。 */
#define __HAL_DMA_GET_COUNTER(dma) TestReadDmaCounter(dma)  /*!< 读取剩余字节数。 */
#define __HAL_DMA_DISABLE_IT(dma, it) ((dma)->HalfEnabled = false)  /*!< 关闭半满中断。 */

/** @brief 单线程主机返回未屏蔽状态。 */
static inline uint32_t __get_PRIMASK(void) { return 0U; }
/** @brief 模拟关中断。 */
static inline void __disable_irq(void) {}
/** @brief 模拟恢复中断。 */
static inline void __set_PRIMASK(uint32_t irq) { (void)irq; }
/** @brief 模拟内存屏障。 */
static inline void __DMB(void) {}

/** @brief 读取模拟毫秒计时。 */
uint32_t HAL_GetTick(void);
/** @brief 读取模拟剩余字节数并可触发复制期间覆盖。 */
uint16_t TestReadDmaCounter(DMA_HandleTypeDef *dma);
/** @brief 模拟启动接收到空闲事件。 */
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *buffer, uint16_t size);
/** @brief 模拟异步终止接收。 */
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *uart);
/** @brief 读取当前模拟事件。 */
HAL_UART_RxEventTypeTypeDef HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *uart);
/** @brief 调用驱动实际接收回调。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size);
/** @brief 调用驱动实际错误回调。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart);

#endif
