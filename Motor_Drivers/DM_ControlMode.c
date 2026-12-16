/**
  * @file    DM_ControlMode.c
  * @brief   两种达妙电机共用的 MIT 给定编码。
  */
#include "DM_ControlMode.h"
#include <math.h>
#include <string.h>

/* 先归一化，再按手册截断到无符号编码。避免大幅值计算跨度时溢出。 */
static uint16_t DM_EncodeSigned(float value, float maximum, uint16_t fullScale)
{
  return (uint16_t)((value / maximum + 1.0f) * (0.5f * fullScale));
}

/**
  * @brief  编码一帧 MIT 给定，供普通发送或需跟踪邮箱完成状态的调用者使用。
  * @param  range 实际驱动器的三个映射幅值。
  * @param  command 位置、速度、增益与前馈转矩给定。
  * @param  data 接收八字节报文；参数无效时保留原内容。
  * @retval true 编码成功，false 参数无效或与特殊指令位型冲突。
  */
bool DM_EncodeMIT(const DM_MITRangeTypeDef *range, const DM_MITCommandTypeDef *command,
                  uint8_t data[8])
{
  if (data == NULL || range == NULL || command == NULL ||
      !isfinite(range->PositionMaxRad) || range->PositionMaxRad <= 0.0f ||
      !isfinite(range->VelocityMaxRadps) || range->VelocityMaxRadps <= 0.0f ||
      !isfinite(range->TorqueMaxNm) || range->TorqueMaxNm <= 0.0f ||
      !(fabsf(command->PositionRad) <= range->PositionMaxRad) ||
      !(fabsf(command->VelocityRadps) <= range->VelocityMaxRadps) ||
      !(fabsf(command->TorqueNm) <= range->TorqueMaxNm) ||
      !(command->Kp >= 0.0f && command->Kp <= 500.0f) ||
      !(command->Kd >= 0.0f && command->Kd <= 5.0f))
  {
    return false;
  }

  uint16_t position = DM_EncodeSigned(command->PositionRad, range->PositionMaxRad, 65535U);
  uint16_t velocity = DM_EncodeSigned(command->VelocityRadps, range->VelocityMaxRadps, 4095U);
  uint16_t kp = (uint16_t)(command->Kp * 4095.0f / 500.0f);
  uint16_t kd = (uint16_t)(command->Kd * 4095.0f / 5.0f);
  uint16_t torque = DM_EncodeSigned(command->TorqueNm, range->TorqueMaxNm, 4095U);

  /* 位置占 16 位，其余四项各占 12 位，从高位开始依次拼入八个字节。 */
  const uint8_t encoded[8] = {
    (uint8_t)(position >> 8), (uint8_t)position,
    (uint8_t)(velocity >> 4), (uint8_t)((velocity << 4) | (kp >> 8)),
    (uint8_t)kp, (uint8_t)(kd >> 4),
    (uint8_t)((kd << 4) | (torque >> 8)), (uint8_t)torque
  };

  /* 排除与清错、使能、失能和设零特殊命令完全相同的位型。 */
  if (position == 65535U && velocity == 4095U && kp == 4095U && kd == 4095U &&
      torque >= 0xFFBU && torque <= 0xFFEU)
  {
    return false;
  }
  memcpy(data, encoded, sizeof(encoded));
  return true;
}
