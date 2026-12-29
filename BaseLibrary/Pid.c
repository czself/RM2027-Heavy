/** @file Pid.c @brief 纯 C PID 计算，历史由调用方按实例保存。 */
#include "Pid.h"
#include <math.h>

/**
 * @brief 清空本环积分与微分历史，复位后首次计算的微分为零。
 * @param[out] state 本环独占的积分与微分历史，调用期间有效。
 */
void Pid_Reset(PidState *state)
{
  *state = (PidState){0};
}


/**
 * @brief 由相邻误差更新低通微分，每环每拍调用一次。
 * @param[in,out] state 本环独占的积分与微分历史，调用期间有效。
 * @param[in] error 本拍目标减反馈，单位 E。
 * @param[in] dt 实际采样间隔，单位 s，须非负。
 * @param[in] filterS 微分低通时间常数，单位 s，零表示直通。
 * @return 滤波后的误差变化率（E/s）。首拍为零，零时间步保持已有微分。
 */
float Pid_UpdateDerivative(PidState *state, float error, float dt, float filterS)
{
  if (state->haveError && dt > 0.0f)
    state->derivative += (error - state->previousError - dt * state->derivative) / (filterS + dt);
  state->previousError = error;
  state->haveError = true;
  return state->derivative;
}


/**
 * @brief 更新积分，处理反向衰减、幅值限制和条件抗饱和。
 * @param[in,out] state 本环独占的积分与微分历史，调用期间有效。
 * @param[in] cfg 本环只读的增益、积分上限及衰减配置。
 * @param[in] error 本拍目标减反馈，单位 E。
 * @param[in] dt 实际采样间隔，单位 s，须非负。
 * @param[in] base 比例项、微分项及前馈之和，单位 U。
 * @param[in] limit 本拍对称输出幅值上限，单位 U，须非负。
 * @return 更新后的积分贡献（U）。
 */
float Pid_UpdateIntegral(PidState *state, const PidConfig *cfg, float error,
                         float dt, float base, float limit)
{
  if (state->integral * error < 0.0f)
    state->integral *= fmaxf(0.0f, 1.0f - cfg->reverseDecayPerS * dt);
  const float next = fmaxf(-cfg->integralLimit, fminf(cfg->integralLimit,
                           state->integral + cfg->ki * error * dt));
  if (fabsf(base + next) <= limit || (base + next) * error < 0.0f)
    state->integral = next;
  return state->integral;
}


/**
 * @brief 按误差计算一拍 PID，合并前馈并限制总输出。
 * @param[in,out] state 本环独占的积分与微分历史，调用期间有效。
 * @param[in] cfg 本环只读的增益、积分上限及衰减配置。
 * @param[in] error 本拍目标减反馈，单位 E。
 * @param[in] dt 实际采样间隔，单位 s，须非负。
 * @param[in] feedForward 调用方提供的前馈输出，单位 U。
 * @param[in] limit 本拍对称输出幅值上限，单位 U，须非负。
 * @return 限幅后的总输出（U）。已在本拍更新积分和微分。
 */
float Pid_Step(PidState *state, const PidConfig *cfg, float error, float dt,
               float feedForward, float limit)
{
  const float derivative = Pid_UpdateDerivative(state, error, dt, cfg->derivativeFilterS);
  const float base = cfg->kp * error + cfg->kd * derivative + feedForward;
  const float integral = Pid_UpdateIntegral(state, cfg, error, dt, base, limit);
  return fmaxf(-limit, fminf(limit, base + integral));
}


/**
 * @brief 对积分或输出进行对称限幅。
 * @param[in] x 待限幅数值，与 cap 同单位。
 * @param[in] cap 对称幅值上限，须非负，与待限幅量同单位。
 * @return 限制在 ±cap 内的值，与输入同单位。
 */
float Pid_Clamp(float x, float cap)
{
  return fminf(cap, fmaxf(-cap, x));
}

/**
 * @brief 检验时间常数、边界等参数是否有限且非负。
 * @param[in] x 待检查的数值。
 * @return 数值有限且非负时返回 true。
 */
static bool Nonnegative(float x)
{
  return isfinite(x) && x >= 0.0f;
}

/**
 * @brief 校验基础增益及可选策略的取值与组合。
 * @param[in] c 本环只读的增益、积分上限及衰减配置。
 * @param[in] o 本环只读优化选项。
 * @return 指针有效、参数及其组合满足约束时返回 true。
 */
static bool ValidOptions(const PidConfig *c, const PidOptions *o)
{
  return c && o && isfinite(c->kp) && isfinite(c->ki) && isfinite(c->kd) &&
    Nonnegative(c->derivativeFilterS) && Nonnegative(c->integralLimit) &&
    Nonnegative(c->reverseDecayPerS) && Nonnegative(o->feedbackFilterS) &&
    Nonnegative(o->outputFilterS) && Nonnegative(o->integralLow) &&
    Nonnegative(o->integralHigh) && (!o->integralHigh || o->integralHigh > o->integralLow) &&
    Nonnegative(o->separation) && Nonnegative(o->backGain) &&
    (o->antiWindup == PID_CONDITIONAL || o->antiWindup == PID_INTEGRAL_CLAMP_ONLY ||
     (o->antiWindup == PID_BACK_CALCULATION && o->backGain > 0.0f));
}

/**
 * @brief 按实际采样时间进行一阶低通滤波。
 * @param[in] input 当前输入，与滤波输出同单位。
 * @param[in] previous 上拍滤波输出，与当前输入同单位。
 * @param[in] dt 实际采样间隔，单位 s，须大于零。
 * @param[in] tau 一阶低通时间常数，单位 s，零表示直通。
 * @return 平滑后的值，与输入同单位。
 */
float Pid_LowPass(float input, float previous, float dt, float tau)
{
  if (tau == 0.0f) return input;
  const float a = 1.0f / (1.0f + tau / dt);
  return a * input + (1.0f - a) * previous;
}

/**
 * @brief 按误差幅值计算变速积分权重。
 * @param[in] error 本拍目标减反馈，单位 E。
 * @param[in] low 全量积分的误差幅值上界，单位 E，须非负。
 * @param[in] high 停止新增积分的误差幅值，单位 E，须大于 low；零表示关闭变速积分。
 * @return 本拍积分增量权重，范围 [0,1]。
 */
float Pid_IntegralWeight(float error, float low, float high)
{
  if (high == 0.0f) return 1.0f;
  return fminf(1.0f, fmaxf(0.0f, (high - fabsf(error)) / (high - low)));
}

/**
 * @brief 计算变速积分的单拍增量。
 * @param[in] error 本拍目标减反馈，单位 E。
 * @param[in] ki 积分增益，单位 U/(E·s)。
 * @param[in] dt 实际采样间隔，单位 s，须非负。
 * @param[in] low 全量积分的误差幅值上界，单位 E，须非负。
 * @param[in] high 停止新增积分的误差幅值，单位 E，须大于 low；零表示关闭变速积分。
 * @return 本拍新增的积分贡献（U），由调用者决定是否累加。
 */
float Pid_VariableIntegralIncrement(float error, float ki, float dt, float low, float high)
{
  return ki * error * dt * Pid_IntegralWeight(error, low, high);
}

/**
 * @brief 将外部前馈加入反馈控制请求。
 * @param[in] feedbackOutput 由反馈控制计算的输出，单位 U。
 * @param[in] ff 当前外部前馈，单位 U。
 * @return 叠加前馈后的请求（U），尚未限幅。
 */
float Pid_AddFeedforward(float feedbackOutput, float ff)
{
  return feedbackOutput + ff;
}

/**
 * @brief 对负测量值作滤波差分，使目标阶跃不直接进入微分项。
 * @param[in,out] state 本环独占的积分与微分历史，调用期间有效。
 * @param[in] measured 当前测量值，单位 E。
 * @param[in] dt 实际采样间隔，单位 s，须非负。
 * @param[in] filterS 微分低通时间常数，单位 s，零表示直通。
 * @return 负测量变化率（E/s），首拍为零。
 */
float Pid_DerivativeOnMeasurement(PidState *state, float measured, float dt, float filterS)
{
  return Pid_UpdateDerivative(state, -measured, dt, filterS);
}

/**
 * @brief 首拍用测量值初始化，后续平滑反馈。
 * @param[in] measured 当前测量值，单位 E。
 * @param[in] previous 上拍滤波输出，与当前输入同单位。
 * @param[in] first 首拍传 true，用当前测量值初始化滤波。
 * @param[in] dt 实际采样间隔，单位 s，须大于零。
 * @param[in] tau 一阶低通时间常数，单位 s，零表示直通。
 * @return 本拍滤波反馈（E）。
 */
float Pid_FilterFeedback(float measured, float previous, bool first, float dt, float tau)
{
  return first ? measured : Pid_LowPass(measured, previous, dt, tau);
}

/**
 * @brief 对控制请求进行一阶低通滤波。
 * @param[in] request 本拍待平滑的输出请求，单位 U。
 * @param[in] previous 上拍滤波输出，与当前输入同单位。
 * @param[in] dt 实际采样间隔，单位 s，须大于零。
 * @param[in] tau 一阶低通时间常数，单位 s，零表示直通。
 * @return 本拍平滑输出（U）。
 */
float Pid_FilterOutput(float request, float previous, float dt, float tau)
{
  return Pid_LowPass(request, previous, dt, tau);
}

/**
 * @brief 判断本拍是否分离积分，并按要求冻结或清零。
 * @param[in,out] integral 指向本环已有积分贡献（U），仅在触发分离并选择清零时改写。
 * @param[in] error 本拍目标减反馈，单位 E。
 * @param[in] threshold 触发分离的误差绝对值，单位 E，零关闭。
 * @param[in] clear 触发分离时 true 清零积分，false 保留已有积分。
 * @return true 表示应跳过本拍积分，false 表示可继续积分。
 */
bool Pid_SeparateIntegral(float *integral, float error, float threshold, bool clear)
{
  if (threshold == 0.0f || fabsf(error) < threshold) return false;
  if (clear) *integral = 0.0f;
  return true;
}

/**
 * @brief 误差与积分反向时衰减旧积分。
 * @param[in] integral 当前积分贡献，单位 U。
 * @param[in] error 本拍目标减反馈，单位 E。
 * @param[in] rate 反向衰减率，单位 1/s，须非负。
 * @param[in] dt 实际采样间隔，单位 s，须非负。
 * @return 衰减后的积分起点（U）。
 */
float Pid_DecayIntegral(float integral, float error, float rate, float dt)
{
  if (integral * error < 0.0f)
    integral *= fmaxf(0.0f, 1.0f - rate * dt);
  return integral;
}

/**
 * @brief 根据含前馈的总请求决定是否接受候选积分。
 * @param[in] previous 尝试本拍增量前的积分贡献，单位 U。
 * @param[in] next 本拍经积分幅值限制的候选积分，单位 U。
 * @param[in] base 比例项、微分项及前馈之和，单位 U。
 * @param[in] error 本拍目标减反馈，单位 E。
 * @param[in] limit 本拍对称输出幅值上限，单位 U，须非负。
 * @return 本拍接受的积分贡献（U）。
 */
float Pid_ConditionalIntegral(float previous, float next, float base, float error, float limit)
{
  float candidate = base + next;
  return fabsf(candidate) <= limit || (candidate > 0.0f && error < 0.0f) ||
         (candidate < 0.0f && error > 0.0f) ? next : previous;
}

/**
 * @brief 按本级输出差回算积分，同一段差额每拍只处理一次。
 * @param[in] integral 当前积分贡献，单位 U。
 * @param[in] applied 本级限制后采用的给定，单位 U。
 * @param[in] requested 本级限制前的请求，单位 U。
 * @param[in] gain 回算增益，单位 1/s，须非负。
 * @param[in] dt 实际采样间隔，单位 s，须非负。
 * @param[in] cap 对称幅值上限，须非负，与待限幅量同单位。
 * @return 回算并限幅后的积分（U），供下一拍使用。
 */
float Pid_BackCalculate(float integral, float applied, float requested,
                        float gain, float dt, float cap)
{
  float weight = fminf(1.0f, gain * dt);
  return Pid_Clamp(integral + (weight * applied - weight * requested), cap);
}

/**
 * @brief 按切换前的给定、比例和前馈反推积分初值。
 * @param[in] applied 本级限制后采用的给定，单位 U。
 * @param[in] proportional 切换时的比例项，单位 U。
 * @param[in] ff 当前外部前馈，单位 U。
 * @param[in] cap 对称幅值上限，须非负，与待限幅量同单位。
 * @return 用于切入闭环的积分初值（U）。
 */
float Pid_TrackIntegral(float applied, float proportional, float ff, float cap)
{
  return Pid_Clamp(applied - proportional - ff, cap);
}

/**
 * @brief 完成一拍可选 PID 计算，保存供本拍外部回算使用的历史。
 * @param[in,out] s 调用方持有的独立控制环状态。
 * @param[in] c 本环只读的增益、积分上限及衰减配置。
 * @param[in] o 本环只读优化选项。
 * @param[in] target 当前目标，与反馈同单位 E。
 * @param[in] feedback 本拍反馈，与目标同单位 E。
 * @param[in] dt 实际采样间隔，单位 s，须大于零。
 * @param[in] ff 当前外部前馈，单位 U。
 * @param[in] limit 本拍对称输出幅值上限，单位 U，须非负。
 * @return 本拍限幅后的输出（U）。输入或配置无效时返回零，并复位传入的有效状态。
 * @note 切换微分来源前须复位或调用 Pid_TrackOutput。
 */
float Pid_StepWithOptions(PidControl *s, const PidConfig *c, const PidOptions *o,
                          float target, float feedback, float dt, float ff, float limit)
{
  if (!s) return 0.0f;
  if (!ValidOptions(c, o) || !isfinite(target) || !isfinite(feedback) ||
      !isfinite(ff) || !isfinite(dt) || dt <= 0.0f || !Nonnegative(limit)) goto invalid;

  float measured = Pid_FilterFeedback(feedback, s->feedback, !s->started, dt, o->feedbackFilterS);
  float error = target - measured;
  float d = o->derivativeOnMeasurement
    ? Pid_DerivativeOnMeasurement(&s->pid, measured, dt, c->derivativeFilterS)
    : Pid_UpdateDerivative(&s->pid, error, dt, c->derivativeFilterS);
  float base = Pid_AddFeedforward(c->kp * error + c->kd * d, ff);
  float i = s->pid.integral;
  const bool separated = Pid_SeparateIntegral(&i, error, o->separation, o->clearOnSeparation);
  if (!separated) {
    i = Pid_DecayIntegral(i, error, c->reverseDecayPerS, dt);
    float increment = Pid_VariableIntegralIncrement(error, c->ki, dt, o->integralLow, o->integralHigh);
    if (!isfinite(i + increment)) goto invalid;
    float next = Pid_Clamp(i + increment, c->integralLimit);
    float candidate = base + next;
    if (!isfinite(candidate)) goto invalid;
    i = o->antiWindup == PID_CONDITIONAL ? Pid_ConditionalIntegral(i, next, base, error, limit) : next;
  }
  float raw = base + i;
  float filtered = Pid_FilterOutput(raw, s->output, dt, o->outputFilterS);
  if (!isfinite(raw) || !isfinite(filtered)) goto invalid;
  s->output = Pid_Clamp(filtered, limit);
  s->correctionGain = (c->ki == 0.0f || separated) ? 0.0f : o->backGain;
  s->dt = dt;
  if (o->antiWindup == PID_BACK_CALCULATION)
    i = Pid_BackCalculate(i, s->output, raw, s->correctionGain, s->dt, c->integralLimit);
  s->pid.integral = i;
  s->feedback = measured;
  s->integralCap = c->integralLimit;
  s->outputCap = limit;
  s->started = s->pending = true;
  return s->output;

invalid:
  *s = (PidControl){0};
  return 0.0f;
}

/**
 * @brief 仅一次接收最近一个计算周期最终提交的给定。
 * @param[in,out] s 调用方持有的独立控制环状态。
 * @param[in] applied 本拍已提交的最终指令（U），绝对值须在本拍输出上限内。
 * @return true 表示已处理；无待处理拍、给定非有限或超界时返回 false 并保留状态。
 */
bool Pid_ApplyOutputFeedback(PidControl *s, float applied)
{
  if (!s || !s->pending || !isfinite(applied) || fabsf(applied) > s->outputCap) return false;
  s->pid.integral = Pid_BackCalculate(s->pid.integral, applied, s->output,
                                    s->correctionGain, s->dt, s->integralCap);
  s->pending = false;
  return true;
}

/**
 * @brief 切换控制来源时预置积分并同步微分及滤波历史。
 * @param[in,out] s 调用方持有的独立控制环状态。
 * @param[in] c 本环只读的增益、积分上限及衰减配置。
 * @param[in] o 本环只读优化选项。
 * @param[in] target 当前目标，与反馈同单位 E。
 * @param[in] feedback 本拍反馈，与目标同单位 E。
 * @param[in] ff 当前外部前馈，单位 U。
 * @param[in] applied 本级限制后采用的给定，单位 U。
 * @param[in] limit 本拍对称输出幅值上限，单位 U，须非负。
 * @return true 表示跟踪完成；无效输入返回 false 并保留原状态。
 */
bool Pid_TrackOutput(PidControl *s, const PidConfig *c, const PidOptions *o,
                     float target, float feedback, float ff, float applied, float limit)
{
  if (!s || !ValidOptions(c, o) || !Nonnegative(limit) || !isfinite(target) ||
      !isfinite(feedback) || !isfinite(applied) || !isfinite(ff)) return false;
  float error = target - feedback;
  float output = Pid_Clamp(applied, limit);
  float integral = output - c->kp * error - ff;
  if (!isfinite(error) || !isfinite(integral)) return false;
  *s = (PidControl){.pid = {.integral = Pid_TrackIntegral(output, c->kp * error, ff, c->integralLimit),
    .previousError = o->derivativeOnMeasurement ? -feedback : error, .haveError = true},
    .feedback = feedback, .output = output, .started = true};
  return true;
}
