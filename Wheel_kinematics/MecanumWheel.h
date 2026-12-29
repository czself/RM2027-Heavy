/**
  * @file    MecanumWheel.h
  * @brief   四个麦轮的主轮轴横向平行，轮缘滚子轴线倾斜 45 度。正轮速为主轮向车头滚动。
  */
#ifndef MECANUMWHEEL_H
#define MECANUMWHEEL_H                    /*!< 防止重复包含 MecanumWheel.h。 */

#include "WheelKinematics.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  float WheelRadiusM;       /*!< 有效滚动半径，m。 */
  float WheelbaseM;         /*!< 前后轮轴中心距（全长），m。 */
  float TrackWidthM;        /*!< 左右轮中心距（全宽），m。 */
} MecanumWheel_InitTypeDef;

/**
 * @brief 给定车体运动，求四个轮子的输出轴角速度。
 * @param[in] geometry 有效滚动半径、完整轴距、完整轮距，单位 m，均须为有限正数。
 * @param[in] velocity 前进、左移为正（m/s），逆时针偏航为正（rad/s）。
 * @param[out] wheels 按 WheelIndex_TypeDef 排列的轮轴 rad/s，向车头滚动为正。
 * @return 四轮结果有效才返回 true 并写出，否则返回 false。
 */
bool MecanumWheel_Inverse(const MecanumWheel_InitTypeDef *geometry,
                  const ChassisVelocity_TypeDef *velocity, WheelSpeed_TypeDef *wheels);
/**
 * @brief 由四轮输出轴角速度反算车体系速度，假设轮地接触无滑移。
 * @param[in] geometry 与逆解使用相同的半径、全轴距和全轮距，单位 m。
 * @param[in] wheels 按右前、左前、左后、右后排列的轮轴 rad/s，已修正安装方向。
 * @param[out] velocity 估计的前进、左移速度（m/s）与偏航速度（rad/s）。
 * @return 成功为 true，几何、指针或结果无效时返回 false 并保留原输出。
 */
bool MecanumWheel_Forward(const MecanumWheel_InitTypeDef *geometry,
                  const WheelSpeed_TypeDef *wheels, ChassisVelocity_TypeDef *velocity);

#ifdef __cplusplus
}
#endif
#endif
