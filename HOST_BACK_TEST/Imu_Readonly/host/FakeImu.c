/** @file FakeImu.c @brief 只读与正式服务回归共用的 SPI2、时钟和串口模拟。 */
#include "FakeImu.h"
#include "Uart1_Buffer.h"
#include "../../Host_Trace/HostTrace.h"
#include <stdarg.h>

SPI_HandleTypeDef hspi2;
GPIO_TypeDef hostPort;
uint8_t accRegs[128], gyroRegs[128]; /*!< 两个独立的模拟寄存器组。 */
unsigned selected, fail; /*!< 已拉低的片选位，以及 SPI 失败注入开关。 */
uint32_t tick; /*!< 模拟时间，ms。 */
char line[200]; /*!< 最近一条串口输出。 */

/** @brief 返回模拟毫秒时标。 */
uint32_t HAL_GetTick(void) { return tick; }
/** @brief 复位串口输出记录。 */
void Uart1Buffer_Init(void) { line[0] = '\0'; }
/** @brief 主机不模拟串口传输耗时。 */
void Uart1Buffer_Poll(void) {}
/** @brief 按 format 格式化变长参数并保存到最近输出。 */
void Uart1Buffer_Printf(const char *format, ...)
{
  va_list args;
  va_start(args, format);
  vsnprintf(line, sizeof line, format, args);
  va_end(args);
}
/** @brief 核对端口 port 和片选 pin，按 level 更新有效片选，禁止两路同时选中。 */
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, unsigned level)
{
  HOST_ASSERT(port == &hostPort);
  if (level == GPIO_PIN_RESET) { HOST_ASSERT(!selected); selected = pin; }
  else { HOST_ASSERT(!selected || selected == pin); selected = 0U; }
}
/** @brief 按 spi 的当前片选模拟 size 字节收发并检查超时上限 timeout，失败返回 HAL_ERROR。 */
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *spi, uint8_t *tx, uint8_t *rx,
                                          uint16_t size, uint32_t timeout)
{
  HOST_ASSERT(spi == &hspi2 && selected && timeout == 5U);
  if (fail) return HAL_ERROR;
  uint8_t *regs = selected == ACC_CS_Pin ? accRegs : gyroRegs;
  if (tx[0] & 0x80U)
  {
    unsigned skip = selected == ACC_CS_Pin ? 2U : 1U;
    HOST_ASSERT(size > skip);
    memset(rx, 0xEE, size);
    memcpy(rx + skip, regs + (tx[0] & 0x7FU), size - skip);
  }
  else { HOST_ASSERT(selected == ACC_CS_Pin && size == 2); regs[tx[0]] = tx[1]; }
  return HAL_OK;
}
