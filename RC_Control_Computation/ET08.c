/** @file ET08.c @brief 沿用步兵解码算法，补充重装接收接口说明。 */
#include "ET08.h"

/** @brief 由 CH5 或 CH6 原始值查找最近的六档中心，偏差超过 200 时返回未知。 */
static uint8_t SwitchIndex(uint16_t raw)
{
  /* 旧队 RF206S 的实测六档中心。容差按最近档位判断。 */
  static const int centres[] = {1896, 1694, 1493, 554, 353, 151};
  int best = 201;
  uint8_t index = ET08_SWITCH_UNKNOWN;
  for (uint8_t i = 0U; i < 6U; i++)
  {
    int delta = (int)raw - centres[i];
    if (delta < 0) delta = -delta;
    if (delta < best)
    {
      best = delta;
      index = i;
    }
  }
  return index;
}

/**
  * @brief  解包 RF206S 的标准 SBUS 帧，保留所有模拟通道和失控标志。
  * @param  data 原始字节。size 为帧长。
  * @param  state 有效帧的解码结果。
  * @retval true 格式正确；控制端仍需判断 Failsafe 和 FrameLost。
  */
bool ET08_Decode(const uint8_t *data, size_t size, ET08_StateTypeDef *state)
{
  if (data == NULL || state == NULL || size != ET08_FRAME_BYTES ||
      data[0] != 0x0FU || data[24] != 0U || (data[23] & 0xF0U)) return false;

  ET08_StateTypeDef s = {0};
  uint32_t bits = 0U;
  unsigned count = 0U, pos = 1U;
  for (unsigned i = 0U; i < 16U; i++)
  {
    while (count < 11U)
    {
      bits |= (uint32_t)data[pos++] << count;
      count += 8U;
    }
    s.Raw[i] = bits & 0x7FFU;
    bits >>= 11;
    count -= 11U;
  }
  s.RightX = (int)s.Raw[0] - 1024;
  s.RightY = (int)s.Raw[1] - 1024;
  s.LeftY = (int)s.Raw[2] - 1024;
  s.LeftX = (int)s.Raw[3] - 1024;
  s.SaSb = SwitchIndex(s.Raw[4]);
  s.SdSc = SwitchIndex(s.Raw[5]);
  s.KnobLeft = (int)s.Raw[6] - 1024;
  s.KnobRight = (int)s.Raw[7] - 1024;
  s.Digital17 = data[23] & 1U;
  s.Digital18 = (data[23] >> 1) & 1U;
  s.FrameLost = (data[23] >> 2) & 1U;
  s.Failsafe = (data[23] >> 3) & 1U;
  *state = s;
  return true;
}
