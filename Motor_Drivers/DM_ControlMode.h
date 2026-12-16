/**
  * @file    DM_ControlMode.h
  * @brief   DM-J4310-2EC 与 DM-J4340-2EC 的本地协议配置。
  */
#ifndef DM_CONTROL_MODE_H
#define DM_CONTROL_MODE_H                 /*!< 防止重复包含 DM_ControlMode.h。 */

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  DM_MODE_DEFAULT = 0,           /*!< 未指定时采用 MIT 模式。 */
  DM_MODE_MIT = 1,               /*!< MIT 模式。 */
  DM_MODE_POSITION_VELOCITY = 2, /*!< 位置速度模式。 */
  DM_MODE_VELOCITY = 3,          /*!< 速度模式。 */
  DM_MODE_FORCE_POSITION = 4     /*!< 力位混控模式。 */
} DM_ControlModeTypeDef;

/** @brief MIT 编码量程，填写该驱动器实际保存的 PMAX、VMAX 和 TMAX。 */
typedef struct
{
  float PositionMaxRad;    /*!< 位置映射幅值，rad。 */
  float VelocityMaxRadps;  /*!< 速度映射幅值，rad/s。 */
  float TorqueMaxNm;       /*!< 转矩映射幅值，N·m。 */
} DM_MITRangeTypeDef;

/** @brief 一次 MIT 控制给定。 */
typedef struct
{
  float PositionRad;       /*!< 目标位置，rad。 */
  float VelocityRadps;     /*!< 目标速度，rad/s。 */
  float Kp;                /*!< 位置增益，0 至 500。 */
  float Kd;                /*!< 速度增益，0 至 5。 */
  float TorqueNm;          /*!< 前馈转矩，N·m。 */
} DM_MITCommandTypeDef;

/** @brief 按模式计算标准帧地址，返回 0xFFFF 表示配置无效。 */
static inline uint16_t DM_CommandID(DM_ControlModeTypeDef mode, uint16_t motorID)
{
  uint16_t offset;
  switch (mode)
  {
    case DM_MODE_DEFAULT:
    case DM_MODE_MIT:               offset = 0x000U; break;
    case DM_MODE_POSITION_VELOCITY: offset = 0x100U; break;
    case DM_MODE_VELOCITY:          offset = 0x200U; break;
    case DM_MODE_FORCE_POSITION:    offset = 0x300U; break;
    default: return 0xFFFFU;
  }
  return motorID <= 0x7FFU - offset ? (uint16_t)(motorID + offset) : 0xFFFFU;
}

bool DM_EncodeMIT(const DM_MITRangeTypeDef *range, const DM_MITCommandTypeDef *command,
                  uint8_t data[8]);

#ifdef __cplusplus
}
#endif
#endif /* DM_CONTROL_MODE_H */
