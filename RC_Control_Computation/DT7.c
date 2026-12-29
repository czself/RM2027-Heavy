/** @file DT7.c @brief 沿用步兵解码算法，补充重装接收接口说明。 */
#include "DT7.h"

/** @brief 从帧内有效的连续两字节读取小端无符号数，不要求指针对齐。 */
static uint16_t ReadLE16(const uint8_t *p)
{
  return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

/**
  * @brief  校验并解析 DR16 的一帧 DBUS 数据。
  * @param  data 接收机的原始字节。size 为实际字节数。
  * @param  state 成功时更新的快照。
  * @retval true 帧有效。
  */
bool DT7_Decode(const uint8_t *data, size_t size, DT7_StateTypeDef *state)
{
  if (data == NULL || state == NULL || size != DT7_FRAME_BYTES) return false;

  DT7_StateTypeDef s = {0};
  s.RightX = (int)(ReadLE16(data) & 0x7FFU) - 1024;
  s.RightY = (int)((ReadLE16(data + 1) >> 3) & 0x7FFU) - 1024;
  s.LeftX = (int)(((data[2] >> 6) | (data[3] << 2) | (data[4] << 10)) & 0x7FFU) - 1024;
  s.LeftY = (int)((ReadLE16(data + 4) >> 1) & 0x7FFU) - 1024;
  s.Dial = (int)(ReadLE16(data + 16) & 0x7FFU) - 1024;
  s.SwitchRight = (data[5] >> 4) & 3U;
  s.SwitchLeft = (data[5] >> 6) & 3U;

  if (s.RightX < -660 || s.RightX > 660 || s.RightY < -660 || s.RightY > 660 ||
      s.LeftX < -660 || s.LeftX > 660 || s.LeftY < -660 || s.LeftY > 660 ||
      s.Dial < -660 || s.Dial > 660 || !s.SwitchRight || !s.SwitchLeft ||
      data[12] > 1U || data[13] > 1U) return false;

  s.MouseX = (int16_t)ReadLE16(data + 6);
  s.MouseY = (int16_t)ReadLE16(data + 8);
  s.MouseZ = (int16_t)ReadLE16(data + 10);
  s.MouseLeft = data[12];
  s.MouseRight = data[13];
  s.Keys = ReadLE16(data + 14);
  *state = s;
  return true;
}
