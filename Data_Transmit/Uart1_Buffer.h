/**
  * @file    Uart1_Buffer.h
  * @brief   USART1 单任务写入、中断发送的环形缓冲接口。
  */
#ifndef UART1_BUFFER_H
#define UART1_BUFFER_H                   /*!< 防止重复包含。 */

#ifdef MC02_SINGLE_DAP_BRIDGE
#include <stdint.h>
/** @brief 任务内发送一条升级应答。data 为字节序列，length 为序列长度。 */
void Uart1Buffer_WriteBytes(const uint8_t *data, uint16_t length);
#endif

#ifndef UART1_RX_ENABLE
#define UART1_RX_ENABLE 0U               /*!< USART1 命令接收开关，仅板1电脑点动专项启用。 */
#endif

/**
 * @brief 上电时在 MX_USART1_UART_Init 后调用，将软件读写位置复位，丢弃尚未发送的旧文本。
 */
void Uart1Buffer_Init(void);

/**
 * @brief 板级任务每轮调用。有待发数据时开启 USART1 发送中断，立即返回。
 */
void Uart1Buffer_Poll(void);

/**
 * @brief 启动阶段或唯一的板级任务格式化一条诊断文本并尝试整条入队。缓冲区剩余空间不足时丢弃本条。
 * @param[in] format 有效的 printf 格式串，后续可变参数须与格式匹配。
 * @note 单条最多入队 511 字节。调用方不能从本接口得到入队或串口发送完成状态。
 */
void Uart1Buffer_Printf(const char *format, ...)
    __attribute__((format(printf, 1, 2)));

#if UART1_RX_ENABLE
/**
 * @brief 单一板级任务轮询 USART1 字节队列，调用一次最多取一个字节，无入参。
 * @return 0 至 255 为数据，-1 表示队列空，-2 表示硬件或队列丢失数据并已丢弃积压字节。
 */
int Uart1Buffer_ReadByte(void);
#endif

/** @brief USART1 专用中断入口，仅由硬件向量调用，发送队首字节并在队空时关闭发送中断。 */
void USART1_IRQHandler(void);

#endif /* UART1_BUFFER_H */
