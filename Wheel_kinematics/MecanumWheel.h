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

bool MecanumWheel_Inverse(const MecanumWheel_InitTypeDef *geometry,
                  const ChassisVelocity_TypeDef *velocity, WheelSpeed_TypeDef *wheels);
bool MecanumWheel_Forward(const MecanumWheel_InitTypeDef *geometry,
                  const WheelSpeed_TypeDef *wheels, ChassisVelocity_TypeDef *velocity);

#ifdef __cplusplus
}
#endif
#endif
