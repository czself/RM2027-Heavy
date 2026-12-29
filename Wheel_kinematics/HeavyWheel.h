/**
  * @file    HeavyWheel.h
  * @brief   重装常态四麦轮的车体速度与 C620 转子转速换算。
  */
#ifndef HEAVY_WHEEL_H
#define HEAVY_WHEEL_H                     /*!< 防止重复包含 HeavyWheel.h。 */

#include "MecanumWheel.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

extern const MecanumWheel_InitTypeDef HeavyWheel_Geometry; /*!< 常态底盘几何尺寸，m。 */

/**
 * @brief 把底盘中心的速度给定换算为四台 C620 的有符号转子目标转速。
 * @param[in] velocity 前进、左移速度（m/s）及逆时针偏航速度（rad/s）。
 * @param[out] rotorRPM 四项 rpm，依次为右前、左前、左后、右后，已计入减速比和安装方向。
 * @return 成功为 true。空指针、非有限输入或换算溢出返回 false，保留原输出。
 */
bool HeavyWheel_InverseRPM(const ChassisVelocity_TypeDef *velocity, float rotorRPM[WHEEL_COUNT]);

/**
 * @brief 用同一采样时段的四轮反馈估计底盘速度，适用于常态四轮接地。
 * @param[in] rotorRPM 板1 CAN1 的 ID1 至 ID4 转子反馈，带符号的原始 rpm，调用方先检查反馈新鲜度。
 * @param[out] velocity 车体前进、左移速度（m/s）及偏航速度（rad/s）。
 * @return 成功为 true。指针无效或正解失败返回 false，保留原输出。
 */
bool HeavyWheel_ForwardRPM(const int16_t rotorRPM[WHEEL_COUNT], ChassisVelocity_TypeDef *velocity);

#ifdef __cplusplus
}
#endif
#endif /* HEAVY_WHEEL_H */
