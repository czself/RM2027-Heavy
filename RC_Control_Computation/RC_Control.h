#ifndef RC_CONTROL_H
#define RC_CONTROL_H                      /*!< 防止重复包含 RC_Control.h。 */

#include "stm32h7xx_hal.h"
#include "DT7.h"
#include "ET08.h"

typedef enum { RC_DT7, RC_ET08 } RC_Protocol;

typedef struct
{
  UART_HandleTypeDef *UART;             /*!< 由 CubeMX 初始化并绑定 RX DMA。 */
  RC_Protocol Protocol;                 /*!< 同一时间选择一个接收机。 */
  uint32_t TimeoutMs;                   /*!< 末次有效输入的最大有效时间。 */
} RC_InitTypeDef;

typedef struct
{
  RC_Protocol Protocol;
  bool Online;                         /*!< 只有新鲜且未失控的输入可用。 */
  bool Failsafe;                       /*!< 收到失控帧后置位，下一有效帧清除。 */
  uint32_t LastGoodTick;               /*!< 最近有效帧的中断时标，ms。 */
  uint32_t GoodFrames, BadFrames;      /*!< 已发布的有效帧数和帧格式错误次数。 */
  uint32_t LostFrames, UartErrors;     /*!< 接收机单独报告丢帧的次数和 UART 错误回调次数。 */
  bool DmaCircular;                     /*!< true 表示当前使用循环 DMA。 */
  uint32_t DmaIdleEvents;                /*!< USART IDLE 通知累计次数。 */
  uint32_t DmaHalfEvents;                /*!< DMA 半传输通知累计次数。 */
  uint32_t DmaFullEvents;                /*!< DMA 全传输通知累计次数。 */
  uint32_t DmaRestarts;                  /*!< 错误后成功重新启动 DMA 的次数。 */
  uint32_t DmaRestartFailures;           /*!< 错误后重新启动 DMA 失败的次数。 */
  uint32_t RxOverruns;                   /*!< 事件队列满或 DMA 覆盖导致的丢弃次数。 */
  union { DT7_StateTypeDef DT7; ET08_StateTypeDef ET08; } Input;  /*!< 仅在线时按 Protocol 读取。 */
} RC_StateTypeDef;

/** @brief 初始化前为调用者的配置填入 ET08 和 200 ms，UART 留空。config 为空时直接返回。 */
void RC_StructInit(RC_InitTypeDef *config);

/**
 * @brief CubeMX 初始化 UART5 后由板1调用一次。
 * @param[in] config 配置按值保存，UART 句柄需常驻，TimeoutMs 必须大于零。
 * @return HAL_OK 表示已启动接收。参数错误、重复启动或 DMA 启动失败返回错误。
 */
HAL_StatusTypeDef RC_Init(const RC_InitTypeDef *config);

/** @brief 板级任务每个服务节拍调用，解码已交接的批次，处理超时及错误，不等待新字节。 */
void RC_Poll(void);

/**
 * @brief 同一板级任务读取最新快照，不能与 RC_Poll 并发调用。
 * @param[out] state 调用者持有的输出。已初始化但离线时清空 Input，保留统计，未初始化或空指针不写。
 * @return 仅在线且未超时返回 true。
 */
bool RC_Read(RC_StateTypeDef *state);

#endif
