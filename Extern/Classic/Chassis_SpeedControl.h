/**
  * @file    Chassis_SpeedControl.h
  * @brief   单轮转子速度闭环。每个轮子使用独立 PID 句柄。
  */
#ifndef CHASSIS_SPEED_CONTROL_H
#define CHASSIS_SPEED_CONTROL_H           /*!< 防止重复包含 Chassis_SpeedControl.h。 */

#include <stdbool.h>
#include "PID.h"

typedef struct
{
  float Kp;                 /*!< 比例系数，电流原始单位 / rpm。 */
  float Ki;                 /*!< 积分系数，电流原始单位 / (rpm * s)。 */
  float CurrentLimit;       /*!< 输出电流绝对值上限，C620 原始单位。 */
  float IntegralLimit;      /*!< 积分输出绝对值上限，C620 原始单位。 */
  float TargetDeadbandRPM;  /*!< 目标转速绝对值不超过此值时清零输出和积分，rpm。 */
  float Kd;                 /*!< 微分系数，电流原始单位 * s / rpm，默认零。 */
  PID_OptimizationTypeDef Optimization; /*!< 六类 PID 优化配置，各轮独立。 */
} Chassis_SpeedControl_InitTypeDef;

typedef struct
{
  Chassis_SpeedControl_InitTypeDef Init; /*!< 初始化参数，可按轮位分别设置。 */
  PID_HandleTypeDef PID;               /*!< 本轮独立 PID 参数与运行状态。 */
  float PreviousTargetRPM;             /*!< 上一次目标，用于识别起步和换向。 */
} Chassis_SpeedControl_HandleTypeDef;

void Chassis_SpeedControl_StructInit(Chassis_SpeedControl_InitTypeDef *init);
bool Chassis_SpeedControl_Init(Chassis_SpeedControl_HandleTypeDef *handle,
                              const Chassis_SpeedControl_InitTypeDef *init);
void Chassis_SpeedControl_Reset(Chassis_SpeedControl_HandleTypeDef *handle);
float Chassis_SpeedControl_Update(Chassis_SpeedControl_HandleTypeDef *handle,
                                 float targetRPM, float measuredRPM, float elapsedS);
float Chassis_SpeedControl_UpdateWithFeedforward(Chassis_SpeedControl_HandleTypeDef *handle,
                                                float targetRPM, float measuredRPM,
                                                float feedforward, float elapsedS);
bool Chassis_SpeedControl_ApplyOutputFeedback(Chassis_SpeedControl_HandleTypeDef *handle,
                                            float appliedCurrent, float elapsedS);

#endif
