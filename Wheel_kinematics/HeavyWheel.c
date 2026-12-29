/**
  * @file    HeavyWheel.c
  * @brief   常态底盘几何与 M3508 传动方向，按交接记录的 ID1 至 ID4 排列。
  */
#include "HeavyWheel.h"
#include <math.h>
#include <stddef.h>

#define HEAVY_WHEEL_REDUCTION (3591.0f / 187.0f) /*!< M3508 转子转数与输出轴转数之比，无量纲。 */
#define WHEEL_RADPS_TO_RPM    9.549296586f        /*!< 60/(2π)，把轴角速度从 rad/s 换算为 rpm。 */

const MecanumWheel_InitTypeDef HeavyWheel_Geometry = {
  .WheelRadiusM = 0.075f,  /*!< 麦轮直径 150 mm，对应滚动半径 0.075 m。 */
  .WheelbaseM = 0.410f,    /*!< 常态下前后轮轴的中心距，m。 */
  .TrackWidthM = 0.550f    /*!< 交接记录的前轮距，用作常态模型轮距，m。 */
};

/* 各轮向车头滚动时 C620 转子 rpm 的符号。 */
static const int8_t rotorDirection[WHEEL_COUNT] = {
  [WHEEL_FRONT_RIGHT] = -1,
  [WHEEL_FRONT_LEFT]  = +1,
  [WHEEL_REAR_LEFT]   = +1,
  [WHEEL_REAR_RIGHT]  = -1
};

/**
 * @brief 先求物理轮速，再换算为电调读数方向。四项都有效才复制到调用者数组，避免只更新部分车轮。
 */
bool HeavyWheel_InverseRPM(const ChassisVelocity_TypeDef *velocity, float rotorRPM[WHEEL_COUNT])
{
  WheelSpeed_TypeDef wheels;
  if (rotorRPM == NULL || !MecanumWheel_Inverse(&HeavyWheel_Geometry, velocity, &wheels))
  {
    return false;
  }

  /* 使用临时数组，任一轮换算溢出时调用者仍看到上一组完整输出。 */
  float result[WHEEL_COUNT];
  for (unsigned i = 0; i < WHEEL_COUNT; ++i)
  {
    result[i] = wheels.Radps[i] * (WHEEL_RADPS_TO_RPM * HEAVY_WHEEL_REDUCTION) * rotorDirection[i];
    if (!isfinite(result[i])) return false;
  }

  for (unsigned i = 0; i < WHEEL_COUNT; ++i) rotorRPM[i] = result[i];
  return true;
}

/**
 * @brief 用各轮安装符号还原物理滚动方向，除以传动比和 rpm 换算系数，得到正解需要的轮轴 rad/s。
 */
bool HeavyWheel_ForwardRPM(const int16_t rotorRPM[WHEEL_COUNT], ChassisVelocity_TypeDef *velocity)
{
  if (rotorRPM == NULL || velocity == NULL) return false;

  WheelSpeed_TypeDef wheels;
  for (unsigned i = 0; i < WHEEL_COUNT; ++i)
  {
    /* C620 给出的是转子 rpm；还原安装方向后除以传动比及单位系数。 */
    wheels.Radps[i] = (float)rotorRPM[i] * rotorDirection[i] / (WHEEL_RADPS_TO_RPM * HEAVY_WHEEL_REDUCTION);
  }

  return MecanumWheel_Forward(&HeavyWheel_Geometry, &wheels, velocity);
}
