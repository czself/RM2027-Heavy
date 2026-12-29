/** @file RC_Control.c
 *  @brief 移植步兵 DT7 和 ET08 切帧及保护逻辑，UART5 交接由 Data_Transmit 负责。
 */
#include "RC_Control.h"
#include "Uart5_Receive.h"
#include <string.h>

static RC_InitTypeDef settings;        /*!< 仅初始化成功后保存 UART5 句柄。 */
static RC_StateTypeDef latest;         /*!< 仅板级任务发布输入。 */
static uint8_t pending[256];           /*!< 跨 DMA 事件保留的半帧或未到空闲边界的 DBUS 批次。 */
static uint16_t pendingLength;         /*!< 尚未解码的字节数。 */
static uint32_t pendingTick;           /*!< 上一次参与拼帧的中断时标，ms。 */
static bool dt7Aligned;                /*!< 已遇到首个串口空闲边界，允许按 18 字节对齐。 */


/** @brief 撤销在线标记和全部输入，保留最近有效时标及累计统计。 */
static void Offline(void)
{
  latest.Online = false;
  memset(&latest.Input, 0, sizeof(latest.Input));
}


/** @brief 为板1建立默认的 RF206S 接收配置，调用方显式提供外设地址。 */
void RC_StructInit(RC_InitTypeDef *config)
{
  if (config != NULL) *config = (RC_InitTypeDef){.Protocol = RC_ET08, .TimeoutMs = 200U};
}


/** @brief 核对生成的字长、校验和协议停止位，匹配后启动接收，不改写 CubeMX 参数。 */
HAL_StatusTypeDef RC_Init(const RC_InitTypeDef *config)
{
  if (settings.UART || !config || !config->UART || !config->TimeoutMs ||
      (config->Protocol != RC_ET08 && config->Protocol != RC_DT7)) return HAL_ERROR;

  UART_HandleTypeDef *uart = config->UART;
  if (uart->Init.BaudRate != 100000U || uart->Init.WordLength != UART_WORDLENGTH_9B ||
      uart->Init.Parity != UART_PARITY_EVEN || uart->Init.Mode != UART_MODE_RX ||
      uart->Init.StopBits != (config->Protocol == RC_ET08 ? UART_STOPBITS_2 : UART_STOPBITS_1))
    return HAL_ERROR;

  HAL_StatusTypeDef status = Uart5Receive_Init(uart);
  if (status != HAL_OK) return status;
  settings = *config;
  latest = (RC_StateTypeDef){.Protocol = config->Protocol};
  return HAL_OK;
}


/** @brief 按接收时标校验和发布整帧。仅格式错误返回 false，供 SBUS 重新寻找帧头。 */
static bool Publish(const uint8_t *frame, unsigned length, uint32_t tick)
{
  if (HAL_GetTick() - tick >= settings.TimeoutMs) return true;
  if (settings.Protocol == RC_DT7)
  {
    if (!DT7_Decode(frame, length, &latest.Input.DT7))
    {
      latest.BadFrames++;
      return false;
    }
  }
  else
  {
    ET08_StateTypeDef decoded;
    if (!ET08_Decode(frame, length, &decoded))
    {
      latest.BadFrames++;
      return false;
    }
    if (decoded.Failsafe)
    {
      latest.Failsafe = true;
      Offline();
      return true;
    }
    if (decoded.FrameLost)
    {
      latest.LostFrames++;
      return true;
    }
    latest.Input.ET08 = decoded;
  }
  latest.Failsafe = false;
  latest.Online = true;
  latest.LastGoodTick = tick;
  latest.GoodFrames++;
  return true;
}


/** @brief 任务拼接跨事件的字节。DBUS 等待空闲边界，SBUS 搜索帧头并核对帧尾。 */
static void DecodeBatch(const uint8_t *bytes, unsigned length, uint32_t tick, bool idle)
{
  if (HAL_GetTick() - tick >= settings.TimeoutMs)
  {
    pendingLength = 0U;
    dt7Aligned = idle;
    return;
  }

  /* 上批在 HT 或 TC 处留下半帧时，不能让长时间中断后的新字节补齐它。 */
  if (pendingLength && tick - pendingTick >= settings.TimeoutMs)
  {
    pendingLength = 0U;
    dt7Aligned = false;
    latest.BadFrames++;
  }
  pendingTick = tick;

  if (settings.Protocol == RC_DT7)
  {
    /* DBUS 没有固定帧头。启动或失步后先等到下一个 IDLE，再收完整批次。 */
    if (!dt7Aligned)
    {
      dt7Aligned = idle;
      return;
    }
    if (pendingLength + length > sizeof(pending))
    {
      latest.BadFrames++;
      pendingLength = 0U;
      dt7Aligned = idle;
      return;
    }
    memcpy(pending + pendingLength, bytes, length);
    pendingLength += length;
    if (!idle) return;
    if (pendingLength % DT7_FRAME_BYTES != 0U) latest.BadFrames++;
    else
      for (unsigned pos = 0U; pos < pendingLength; pos += DT7_FRAME_BYTES)
        Publish(pending + pos, DT7_FRAME_BYTES, tick);
    pendingLength = 0U;
    return;
  }

  for (unsigned pos = 0U; pos < length; pos++)
  {
    if (pendingLength == 0U && bytes[pos] != 0x0FU) continue;
    pending[pendingLength++] = bytes[pos];
    if (pendingLength == ET08_FRAME_BYTES)
    {
      /* 只尝试一遍解码，失败时保留候选帧头处的后缀。 */
      if (!Publish(pending, ET08_FRAME_BYTES, tick))
      {
        unsigned next = 1U;
        while (next < ET08_FRAME_BYTES && pending[next] != 0x0FU) next++;
        pendingLength = ET08_FRAME_BYTES - next;
        memmove(pending, pending + next, pendingLength);
      }
      else pendingLength = 0U;
    }
  }
  if (idle && pendingLength != 0U)
  {
    latest.BadFrames++;
    pendingLength = 0U;
  }
}


/** @brief 每轮先交接批次，采集失步时丢弃半帧，满超时立即清除输入。 */
void RC_Poll(void)
{
  if (!settings.UART) return;
  if (!Uart5Receive_Poll(DecodeBatch))
  {
    pendingLength = 0U;
    dt7Aligned = false;
    Offline();
  }
  if (latest.Online && HAL_GetTick() - latest.LastGoodTick >= settings.TimeoutMs) Offline();
}


/** @brief 合并任务快照和中断统计，读取时再检查一次异常和时效。 */
bool RC_Read(RC_StateTypeDef *state)
{
  if (!state || !settings.UART) return false;
  Uart5ReceiveStatus status = {0};
  bool ready = Uart5Receive_ReadStatus(&status);
  *state = latest;
  state->DmaCircular = status.Circular;
  state->UartErrors = status.Errors;
  state->DmaIdleEvents = status.Idle;
  state->DmaHalfEvents = status.Half;
  state->DmaFullEvents = status.Full;
  state->DmaRestarts = status.Restarts;
  state->DmaRestartFailures = status.Failures;
  state->RxOverruns = status.Overruns;
  if (!ready || HAL_GetTick() - state->LastGoodTick >= settings.TimeoutMs)
  {
    state->Online = false;
    memset(&state->Input, 0, sizeof(state->Input));
  }
  return state->Online;
}
