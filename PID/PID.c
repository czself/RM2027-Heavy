/**
  * @file    PID.c
  * @brief   位置式 PID，支持可配置滤波、积分优化、前馈及内外部抗饱和。
  */
#include "PID.h"
#include <math.h>
#include <stddef.h>

static float Limit(float value, float maximum)
{
  return fminf(maximum, fmaxf(-maximum, value));
}

/* 一阶低通使用实际采样时间，时间常数为零时直通。 */
static float Filter(float input, float previous, float timeS, float elapsedS)
{
  if (timeS == 0.0f)
  {
    return input;
  }
  float weight = 1.0f / (1.0f + timeS / elapsedS);
  return weight * input + (1.0f - weight) * previous;
}

static bool Nonnegative(float value)
{
  return isfinite(value) && value >= 0.0f;
}

/**
  * @brief  填写默认参数，新增优化关闭，保留条件积分抗饱和。
  * @param  init 接收默认配置，增益为零，输出及积分限幅为 1。
  */
void PID_StructInit(PID_InitTypeDef *init)
{
  if (init == NULL)
  {
    return;
  }
  *init = (PID_InitTypeDef){
    .Kp = 0.0f,
    .Ki = 0.0f,
    .Kd = 0.0f,
    .OutputLimit = 1.0f,
    .IntegralLimit = 1.0f
  };
}

/**
  * @brief  校验配置、复制参数并清除历史，失败时保留原句柄。
  * @param  handle 独立控制器句柄。
  * @param  init 增益、限幅及优化参数，所有数值须为有限数。
  * @retval true 初始化成功，false 配置无效。
  */
bool PID_Init(PID_HandleTypeDef *handle, const PID_InitTypeDef *init)
{
  if (handle == NULL || init == NULL)
  {
    return false;
  }
  const PID_OptimizationTypeDef *opt = &init->Optimization;
  if (!Nonnegative(init->Kp) || !Nonnegative(init->Ki) || !Nonnegative(init->Kd) ||
      !isfinite(init->OutputLimit) || init->OutputLimit <= 0.0f ||
      !Nonnegative(init->IntegralLimit) || init->IntegralLimit > init->OutputLimit ||
      !Nonnegative(opt->FeedbackFilterTimeS) || !Nonnegative(opt->DerivativeFilterTimeS) ||
      !Nonnegative(opt->OutputFilterTimeS) || !Nonnegative(opt->VariableIntegralLow) ||
      !Nonnegative(opt->VariableIntegralHigh) || !Nonnegative(opt->IntegralSeparationThreshold) ||
      !Nonnegative(opt->BackCalculationGain))
  {
    return false;
  }
  if ((opt->VariableIntegralHigh > 0.0f && opt->VariableIntegralHigh <= opt->VariableIntegralLow) ||
      (opt->SeparationMode != PID_INTEGRAL_SEPARATION_FREEZE &&
       opt->SeparationMode != PID_INTEGRAL_SEPARATION_CLEAR) ||
      (opt->AntiWindup != PID_ANTI_WINDUP_CONDITIONAL &&
       opt->AntiWindup != PID_ANTI_WINDUP_NONE &&
       opt->AntiWindup != PID_ANTI_WINDUP_BACK_CALCULATION) ||
      (opt->AntiWindup == PID_ANTI_WINDUP_BACK_CALCULATION && opt->BackCalculationGain <= 0.0f))
  {
    return false;
  }
  *handle = (PID_HandleTypeDef){.Init = *init};
  return true;
}

/**
  * @brief  保留配置，清除积分、滤波、微分历史及待处理的外部输出反馈。
  * @param  handle 待复位的控制器句柄。
  */
void PID_Reset(PID_HandleTypeDef *handle)
{
  if (handle == NULL)
  {
    return;
  }
  PID_InitTypeDef PID_InitStructure = handle->Init;
  *handle = (PID_HandleTypeDef){.Init = PID_InitStructure};
}

/**
  * @brief  使用零外部前馈进行计算，兼容原有四参数调用。
  * @param  handle 已初始化的独立句柄。
  * @param  target 目标值，与 feedback 使用相同单位和正方向。
  * @param  feedback 当前反馈值。
  * @param  elapsedS 实际采样间隔，秒，必须大于零。
  * @retval 限幅后的输出，无效输入会清除状态并返回零。
  */
float PID_Calculate(PID_HandleTypeDef *handle, float target,
                    float feedback, float elapsedS)
{
  return PID_CalculateWithFeedforward(handle, target, feedback, 0.0f, elapsedS);
}

/**
  * @brief  计算 P、I、D 和外部前馈，依次处理输出滤波及限幅。
  * @param  handle 已初始化的独立句柄。
  * @param  target 当前目标值。
  * @param  feedback 当前原始反馈。
  * @param  feedforward 与输出同单位的外部前馈，启用后参与统一限幅和抗饱和。
  * @param  elapsedS 距离上次计算的秒数。
  * @retval 限幅后的输出，输入或计算无效时复位并返回零。
  */
float PID_CalculateWithFeedforward(PID_HandleTypeDef *handle, float target,
                                   float feedback, float feedforward, float elapsedS)
{
  if (handle == NULL)
  {
    return 0.0f;
  }
  if (!isfinite(target) || !isfinite(feedback) || !isfinite(feedforward) ||
      !isfinite(elapsedS) || elapsedS <= 0.0f)
  {
    PID_Reset(handle);
    return 0.0f;
  }
  const PID_InitTypeDef *init = &handle->Init;
  const PID_OptimizationTypeDef *opt = &init->Optimization;
  float filteredFeedback = feedback;
  if (handle->HasHistory)
  {
    filteredFeedback = Filter(feedback, handle->FilteredFeedback, opt->FeedbackFilterTimeS, elapsedS);
  }
  float error = target - filteredFeedback;
  float proportional = init->Kp * error;
  float derivative = 0.0f;
  if (handle->HasHistory && init->Kd > 0.0f)
  {
    float change = error - handle->PreviousError;
    if (opt->DerivativeOnMeasurement)
    {
      change = handle->PreviousFeedback - filteredFeedback;
    }
    float rawDerivative = init->Kd * change / elapsedS;
    if (!isfinite(rawDerivative))
    {
      PID_Reset(handle);
      return 0.0f;
    }
    derivative = Filter(rawDerivative, handle->Derivative, opt->DerivativeFilterTimeS, elapsedS);
  }

  float magnitude = fabsf(error);
  bool separated = opt->IntegralSeparationThreshold > 0.0f &&
                   magnitude >= opt->IntegralSeparationThreshold;
  float integralBefore = handle->Integral;
  if (separated && opt->SeparationMode == PID_INTEGRAL_SEPARATION_CLEAR)
  {
    integralBefore = 0.0f;
  }
  float ratio = 1.0f;
  if (opt->VariableIntegralHigh > 0.0f)
  {
    ratio = fminf(1.0f, fmaxf(0.0f, (opt->VariableIntegralHigh - magnitude) /
                                  (opt->VariableIntegralHigh - opt->VariableIntegralLow)));
  }
  float increment = 0.0f;
  if (!separated)
  {
    increment = init->Ki * error * elapsedS * ratio;
  }
  if (!isfinite(error) || !isfinite(proportional) || !isfinite(increment))
  {
    PID_Reset(handle);
    return 0.0f;
  }
  float integral = Limit(integralBefore + increment, init->IntegralLimit);
  float appliedFeedforward = opt->FeedforwardEnabled ? feedforward : 0.0f;
  float rawOutput = proportional + integral + derivative + appliedFeedforward;
  if (!isfinite(rawOutput))
  {
    PID_Reset(handle);
    return 0.0f;
  }

  /* 使用含前馈的总请求判断饱和，滤波后的较小输出不会掩盖限幅需求。 */
  if (opt->AntiWindup == PID_ANTI_WINDUP_CONDITIONAL &&
      ((rawOutput > init->OutputLimit && error > 0.0f) ||
       (rawOutput < -init->OutputLimit && error < 0.0f)))
  {
    integral = integralBefore;
    rawOutput = proportional + integral + derivative + appliedFeedforward;
  }
  float filteredOutput = Filter(rawOutput, handle->Output, opt->OutputFilterTimeS, elapsedS);
  float output = Limit(filteredOutput, init->OutputLimit);
  if (!isfinite(rawOutput) || !isfinite(filteredOutput))
  {
    PID_Reset(handle);
    return 0.0f;
  }
  /* 回算按本周期实际输出与总请求之差修正积分，下一周期使用修正值。 */
  if (opt->AntiWindup == PID_ANTI_WINDUP_BACK_CALCULATION && init->Ki > 0.0f &&
      !(separated && opt->SeparationMode == PID_INTEGRAL_SEPARATION_CLEAR))
  {
    float weight = fminf(opt->BackCalculationGain * elapsedS, 1.0f);
    integral = Limit(integral + (weight * output - weight * rawOutput), init->IntegralLimit);
  }
  handle->Error = error;
  handle->Proportional = proportional;
  handle->Integral = integral;
  handle->Derivative = derivative;
  handle->Feedforward = appliedFeedforward;
  handle->FilteredFeedback = filteredFeedback;
  handle->PreviousFeedback = filteredFeedback;
  handle->UnconstrainedOutput = rawOutput;
  handle->Output = output;
  handle->AppliedOutput = output;
  handle->PreviousError = error;
  handle->HasHistory = true;
  handle->OutputFeedbackPending = true;
  return output;
}

/**
  * @brief  接收功率限制等下游处理后的最终给定，回算本实例积分。
  * @param  handle 刚完成一次计算的句柄。
  * @param  appliedOutput 本周期最终下发给执行器的指令，和 PID 输出同单位。
  * @param  elapsedS 对应本周期的时间间隔，秒。
  * @retval true 已处理，false 输入无效或本周期已处理过。
  * @note   每次计算后最多调用一次。以最终给定减 PID 请求输出回算，避免重复内部限幅修正。
  */
bool PID_ApplyOutputFeedback(PID_HandleTypeDef *handle, float appliedOutput, float elapsedS)
{
  if (handle == NULL || !handle->OutputFeedbackPending || !isfinite(appliedOutput) ||
      !isfinite(elapsedS) || elapsedS <= 0.0f)
  {
    return false;
  }
  if (fabsf(appliedOutput) > handle->Init.OutputLimit)
  {
    return false;
  }
  const PID_OptimizationTypeDef *opt = &handle->Init.Optimization;
  bool clear = opt->IntegralSeparationThreshold > 0.0f &&
               fabsf(handle->Error) >= opt->IntegralSeparationThreshold &&
               opt->SeparationMode == PID_INTEGRAL_SEPARATION_CLEAR;
  if (opt->BackCalculationGain > 0.0f && handle->Init.Ki > 0.0f && !clear)
  {
    float weight = fminf(opt->BackCalculationGain * elapsedS, 1.0f);
    handle->Integral = Limit(handle->Integral + (weight * appliedOutput - weight * handle->Output),
                             handle->Init.IntegralLimit);
  }
  handle->AppliedOutput = appliedOutput;
  handle->OutputFeedbackPending = false;
  return true;
}

/**
  * @brief  预置积分以衔接外部手动给定，并初始化反馈、微分及滤波历史。
  * @param  handle 已初始化的独立控制器。
  * @param  target 当前目标。
  * @param  feedback 当前反馈。
  * @param  output 外部实际给定，按 OutputLimit 限幅。
  * @note   前馈和微分状态清零，积分按限幅输出减比例项反推。
  */
void PID_TrackOutput(PID_HandleTypeDef *handle, float target,
                     float feedback, float output)
{
  if (handle == NULL)
  {
    return;
  }
  float error = target - feedback;
  float proportional = handle->Init.Kp * error;
  if (!isfinite(target) || !isfinite(feedback) || !isfinite(output) ||
      !isfinite(error) || !isfinite(proportional))
  {
    PID_Reset(handle);
    return;
  }
  PID_Reset(handle);
  handle->Error = error;
  handle->Proportional = proportional;
  handle->Output = Limit(output, handle->Init.OutputLimit);
  handle->Integral = Limit(handle->Output - proportional, handle->Init.IntegralLimit);
  handle->UnconstrainedOutput = proportional + handle->Integral;
  handle->AppliedOutput = handle->Output;
  handle->FilteredFeedback = feedback;
  handle->PreviousFeedback = feedback;
  handle->PreviousError = error;
  handle->HasHistory = true;
}
