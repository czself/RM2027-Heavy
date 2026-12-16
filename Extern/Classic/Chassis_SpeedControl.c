/**
  * @file    Chassis_SpeedControl.c
  * @brief   转子 rpm 反馈闭环，输出 C620 电流原始给定。
  */
#include "Chassis_SpeedControl.h"
#include <math.h>
#include <stddef.h>

/**
  * @brief  填写当前悬空、未安装云台底盘的调试初值。
  * @param  init 接收默认参数的结构体。
  */
void Chassis_SpeedControl_StructInit(Chassis_SpeedControl_InitTypeDef *init)
{
  if (init == NULL) return;
  *init = (Chassis_SpeedControl_InitTypeDef){
    .Kp = 8.0f,
    .Ki = 10.0f,
    .CurrentLimit = 10000.0f,
    .IntegralLimit = 3000.0f,
    .TargetDeadbandRPM = 1.0f,
    .Kd = 0.0f,
    .Optimization = {
      .AntiWindup = PID_ANTI_WINDUP_CONDITIONAL
    }
  };
}

/**
  * @brief  检查配置并初始化一个轮子的控制器。
  * @param  handle 独立轮位句柄。
  * @param  init PID、输出限幅及目标死区，电流使用 C620 原始单位。
  * @retval true 配置有效，false 参数无效。
  */
bool Chassis_SpeedControl_Init(Chassis_SpeedControl_HandleTypeDef *handle,
                              const Chassis_SpeedControl_InitTypeDef *init)
{
  if (handle == NULL || init == NULL) return false;
  if (!isfinite(init->CurrentLimit) || init->CurrentLimit > 16384.0f ||
      !isfinite(init->TargetDeadbandRPM) || init->TargetDeadbandRPM < 0.0f)
  {
    return false;
  }
  PID_InitTypeDef pidInit = {
    .Kp = init->Kp,
    .Ki = init->Ki,
    .Kd = init->Kd,
    .OutputLimit = init->CurrentLimit,
    .IntegralLimit = init->IntegralLimit,
    .Optimization = init->Optimization
  };
  Chassis_SpeedControl_HandleTypeDef state = {.Init = *init};
  if (!PID_Init(&state.PID, &pidInit))
  {
    return false;
  }
  *handle = state;
  return true;
}

/** @brief 停车、失联或控制来源切换时清除本轮 PID 历史。 */
void Chassis_SpeedControl_Reset(Chassis_SpeedControl_HandleTypeDef *handle)
{
  if (handle == NULL) return;
  PID_Reset(&handle->PID);
  handle->PreviousTargetRPM = 0.0f;
}

/**
  * @brief  按实际采样间隔计算电流，输出饱和时抑制同向积分累积。
  * @param  handle 已初始化的轮位句柄。
  * @param  targetRPM 减速器前的目标转子转速，rpm。
  * @param  measuredRPM CAN 反馈的转子转速，rpm。
  * @param  elapsedS 本次与上次计算的间隔，s。
  * @retval 有符号 C620 电流原始给定。
  */
float Chassis_SpeedControl_Update(Chassis_SpeedControl_HandleTypeDef *handle,
                                 float targetRPM, float measuredRPM, float elapsedS)
{
  return Chassis_SpeedControl_UpdateWithFeedforward(handle, targetRPM, measuredRPM, 0.0f, elapsedS);
}

/**
  * @brief  带外部电流前馈的轮速控制，目标死区和换向处理后调用通用 PID。
  * @param  handle 已初始化的轮位句柄。
  * @param  targetRPM 目标转子转速，rpm。
  * @param  measuredRPM CAN 反馈转子转速，rpm。
  * @param  feedforward 外部电流前馈，C620 原始单位。
  * @param  elapsedS 当前控制周期，秒。
  * @retval 本周期电流请求。
  */
float Chassis_SpeedControl_UpdateWithFeedforward(Chassis_SpeedControl_HandleTypeDef *handle,
                                                float targetRPM, float measuredRPM,
                                                float feedforward, float elapsedS)
{
  if (handle == NULL) return 0.0f;
  const Chassis_SpeedControl_InitTypeDef *init = &handle->Init;
  if (!isfinite(targetRPM) || !isfinite(measuredRPM) || !isfinite(feedforward) ||
      !isfinite(elapsedS) || elapsedS <= 0.0f ||
      fabsf(targetRPM) <= init->TargetDeadbandRPM)
  {
    Chassis_SpeedControl_Reset(handle);
    return 0.0f;
  }

  /* 新起步和换向清除原方向积分，当前周期立即按转速误差计算输出。 */
  if (fabsf(handle->PreviousTargetRPM) <= init->TargetDeadbandRPM ||
      (targetRPM > 0.0f) != (handle->PreviousTargetRPM > 0.0f))
  {
    Chassis_SpeedControl_Reset(handle);
  }
  handle->PreviousTargetRPM = targetRPM;
  return PID_CalculateWithFeedforward(&handle->PID, targetRPM, measuredRPM, feedforward, elapsedS);
}

/**
  * @brief  将功率分配后的最终电流给定反馈到对应轮位的 PID。
  * @param  handle 刚计算过电流请求的轮位句柄。
  * @param  appliedCurrent 最终下发的 C620 电流原始给定。
  * @param  elapsedS 对应控制周期，秒。
  * @retval true 处理完成，false 本周期不可反馈或参数无效。
  */
bool Chassis_SpeedControl_ApplyOutputFeedback(Chassis_SpeedControl_HandleTypeDef *handle,
                                            float appliedCurrent, float elapsedS)
{
  if (handle == NULL)
  {
    return false;
  }
  return PID_ApplyOutputFeedback(&handle->PID, appliedCurrent, elapsedS);
}
