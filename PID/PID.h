/**
  * @file    PID.h
  * @brief   独立实例的位置式 PID，支持滤波、积分优化、前馈及内外部抗饱和。
  */
#ifndef RM2027_PID_H
#define RM2027_PID_H                      /*!< 防止重复包含 PID.h。 */

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  PID_ANTI_WINDUP_CONDITIONAL = 0, /*!< 饱和时停止同向积分，默认方式。 */
  PID_ANTI_WINDUP_NONE,            /*!< 使用积分硬限幅。 */
  PID_ANTI_WINDUP_BACK_CALCULATION /*!< 按限幅前后的输出差回算积分。 */
} PID_AntiWindupMode;

typedef enum
{
  PID_INTEGRAL_SEPARATION_FREEZE = 0, /*!< 大误差时保留已有积分。 */
  PID_INTEGRAL_SEPARATION_CLEAR       /*!< 大误差时清除已有积分。 */
} PID_IntegralSeparationMode;

typedef struct
{
  float FeedbackFilterTimeS;         /*!< 反馈低通时间常数，s，零表示直接使用反馈。 */
  float DerivativeFilterTimeS;       /*!< 微分低通时间常数，s，零表示直接使用微分。 */
  float OutputFilterTimeS;           /*!< 输出低通时间常数，s，零表示直接输出。 */
  float VariableIntegralLow;         /*!< 完整积分误差绝对值上限，和输入同单位。 */
  float VariableIntegralHigh;        /*!< 停止积分误差绝对值下限，零表示关闭变速积分。 */
  float IntegralSeparationThreshold; /*!< 积分分离误差阈值，零表示关闭。 */
  PID_IntegralSeparationMode SeparationMode; /*!< 大误差时冻结或清除积分。 */
  bool DerivativeOnMeasurement;      /*!< true 使用反馈负微分，false 使用误差微分。 */
  bool FeedforwardEnabled;           /*!< 是否将外部前馈叠加到总输出。 */
  PID_AntiWindupMode AntiWindup;      /*!< 内部输出饱和时的积分处理方式。 */
  float BackCalculationGain;         /*!< 回算增益，1/s，同时用于外部输出反馈。 */
} PID_OptimizationTypeDef;

typedef struct
{
  float Kp;            /*!< 比例增益，输出单位 / 输入单位。 */
  float Ki;            /*!< 积分增益，输出单位 / (输入单位 * s)。 */
  float Kd;            /*!< 微分增益，输出单位 * s / 输入单位。 */
  float OutputLimit;   /*!< 输出绝对值上限，必须大于零。 */
  float IntegralLimit; /*!< 积分输出绝对值上限，范围为 0 至 OutputLimit。 */
  PID_OptimizationTypeDef Optimization; /*!< 各优化独立配置，全零沿用基础条件积分。 */
} PID_InitTypeDef;

typedef struct
{
  PID_InitTypeDef Init; /*!< 本实例参数，初始化时复制。 */
  float Error;         /*!< 本周期目标减反馈的误差。 */
  float Proportional;  /*!< 本周期比例输出。 */
  float Integral;      /*!< 当前积分输出，已经包含 Ki。 */
  float Derivative;    /*!< 本周期微分输出。 */
  float Output;        /*!< 最近一次计算或跟踪的限幅输出。 */
  float PreviousError; /*!< 上一周期误差。 */
  bool HasHistory;     /*!< 是否已有有效误差历史，首周期微分为零。 */
  float FilteredFeedback; /*!< 本周期滤波后的反馈，首周期用当前反馈初始化。 */
  float PreviousFeedback; /*!< 上周期滤波反馈，用于微分先行。 */
  float Feedforward;      /*!< 本周期参与叠加的外部前馈。 */
  float UnconstrainedOutput; /*!< 当前 P、I、D、前馈之和，输出滤波和限幅之前。 */
  float AppliedOutput;    /*!< 最新收到的外部最终给定，未反馈时等于请求输出。 */
  bool OutputFeedbackPending; /*!< 每次计算完成后允许接收一次外部输出反馈。 */
} PID_HandleTypeDef;

void PID_StructInit(PID_InitTypeDef *init);
bool PID_Init(PID_HandleTypeDef *handle, const PID_InitTypeDef *init);
void PID_Reset(PID_HandleTypeDef *handle);
float PID_Calculate(PID_HandleTypeDef *handle, float target,
                    float feedback, float elapsedS);
float PID_CalculateWithFeedforward(PID_HandleTypeDef *handle, float target,
                                   float feedback, float feedforward, float elapsedS);
bool PID_ApplyOutputFeedback(PID_HandleTypeDef *handle, float appliedOutput, float elapsedS);
void PID_TrackOutput(PID_HandleTypeDef *handle, float target,
                     float feedback, float output);

#ifdef __cplusplus
}
#endif

#endif
