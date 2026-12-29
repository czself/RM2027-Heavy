#ifndef HOST_USART_H
#define HOST_USART_H  /*!< 防止重复包含 usart.h。 */
#include "stm32h7xx_hal.h"
extern UART_HandleTypeDef huart5;
typedef struct { uint32_t ISR; uint32_t TDR; uint32_t CR1; } HostUsart;
enum { USART1_IRQn = 37 };
#define USART_CR1_TXEIE_TXFNFIE (1U << 7) /*!< 主机模拟 USART1 发送寄存器空中断使能位。 */
/** @brief 验证串口中断号、抢占优先级及子优先级。 */
void HAL_NVIC_SetPriority(int irq, uint32_t priority, uint32_t sub);
/** @brief 记录启用的模拟中断号。 */
void HAL_NVIC_EnableIRQ(int irq);
extern HostUsart hostUsart1;
#define USART1 (&hostUsart1)  /*!< 主机测试使用的模拟 USART1 寄存器地址。 */
#define USART_ISR_TXE_TXFNF 1U  /*!< 主机测试模拟的发送寄存器可写标志，置位时可写入下一字节。 */
#endif
