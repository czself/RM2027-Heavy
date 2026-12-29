/** @file Pid.h @brief 离散 PID 与可独立调用的微分滤波、积分抗饱和接口。 */
#ifndef BASE_LIBRARY_PID_H
#define BASE_LIBRARY_PID_H /*!< 通用 PID 接口头文件保护。 */

#include <stdbool.h>

/** @brief 调用方提供的参数，误差单位记为 E，输出单位记为 U。 */
typedef struct
{
  float kp;                 /*!< 比例增益，U/E。 */
  float ki;                 /*!< 积分增益，U/(E·s)。 */
  float kd;                 /*!< 微分增益，U·s/E。 */
  float derivativeFilterS;  /*!< 微分低通时间常数，s，零表示直接差分。 */
  float integralLimit;      /*!< 积分贡献的绝对值上限，U。 */
  float reverseDecayPerS;   /*!< 积分与误差反向时的衰减率，1/s，零表示关闭。 */
} PidConfig;

/** @brief 每个控制环独占一份历史，首次使用可用 {0} 初始化。 */
typedef struct
{
  float integral;       /*!< 积分贡献，U。 */
  float previousError;  /*!< 上拍误差，E。 */
  float derivative;     /*!< 滤波后的误差变化率，E/s。 */
  bool haveError;       /*!< 已记录可供下次差分的误差。 */
} PidState;

/**
 * @brief 清空本环积分与微分历史，复位后首次计算的微分为零。
 * @param[out] state 本环独占的积分与微分历史，调用期间有效。
 */
void Pid_Reset(PidState *state);

/**
 * @brief 由相邻误差更新低通微分，每环每拍调用一次。
 * @param[in,out] state 本环独占的积分与微分历史，调用期间有效。
 * @param[in] error 本拍目标减反馈，单位 E。
 * @param[in] dt 实际采样间隔，单位 s，须非负。
 * @param[in] filterS 微分低通时间常数，单位 s，零表示直通。
 * @return 滤波后的误差变化率（E/s）。首拍为零，零时间步保持已有微分。
 */
float Pid_UpdateDerivative(PidState *state, float error, float dt, float filterS);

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
                         float dt, float base, float limit);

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
               float feedForward, float limit);

/** @brief 内部抗饱和策略，各模式均保留积分和总输出幅值限制。 */
typedef enum {
  PID_CONDITIONAL = 0, PID_BACK_CALCULATION, PID_INTEGRAL_CLAMP_ONLY
} PidAntiWindup;

/** @brief 选配参数，零初始化时使用误差微分与条件积分，其余优化关闭。 */
typedef struct {
  float feedbackFilterS, outputFilterS; /*!< 反馈和输出的一阶滤波时间常数，s。 */
  float integralLow, integralHigh;      /*!< 变速积分的误差幅值区间，E；high 为零关闭。 */
  float separation;                     /*!< 积分分离误差幅值，E；零关闭。 */
  bool clearOnSeparation;               /*!< 达到分离阈值时清空积分，否则保持。 */
  bool derivativeOnMeasurement;         /*!< 对负反馈量作差分，消除目标阶跃的微分冲击。 */
  PidAntiWindup antiWindup;              /*!< 内部饱和处理方式。 */
  float backGain;                       /*!< 内、外回算增益，1/s；零关闭。 */
} PidOptions;

/** @brief 可选控制环，每环独占并用 {0} 初始化；整组置零即可复位。 */
typedef struct {
  PidState pid;                         /*!< 积分和所选微分输入的历史。 */
  float feedback, output;               /*!< 本拍滤波反馈 E 和限幅后输出 U。 */
  float correctionGain, dt, integralCap; /*!< 本拍回算增益（1/s）、间隔（s）与积分上限 U。 */
  float outputCap;                      /*!< 本拍允许回传的最大给定幅值 U。 */
  bool started, pending;                /*!< 滤波已有历史、本拍可接收一次输出反馈。 */
} PidControl;

/**
 * @brief 按实际采样时间进行一阶低通滤波。
 * @param[in] input 当前输入，与滤波输出同单位。
 * @param[in] previous 上拍滤波输出，与当前输入同单位。
 * @param[in] dt 实际采样间隔，单位 s，须大于零。
 * @param[in] tau 一阶低通时间常数，单位 s，零表示直通。
 * @return 平滑后的值，与输入同单位。
 */
float Pid_LowPass(float input, float previous, float dt, float tau);

/**
 * @brief 按误差幅值计算变速积分权重。
 * @param[in] error 本拍目标减反馈，单位 E。
 * @param[in] low 全量积分的误差幅值上界，单位 E，须非负。
 * @param[in] high 停止新增积分的误差幅值，单位 E，须大于 low；零表示关闭变速积分。
 * @return 本拍积分增量权重，范围 [0,1]。
 */
float Pid_IntegralWeight(float error, float low, float high);

/**
 * @brief 计算变速积分的单拍增量。
 * @param[in] error 本拍目标减反馈，单位 E。
 * @param[in] ki 积分增益，单位 U/(E·s)。
 * @param[in] dt 实际采样间隔，单位 s，须非负。
 * @param[in] low 全量积分的误差幅值上界，单位 E，须非负。
 * @param[in] high 停止新增积分的误差幅值，单位 E，须大于 low；零表示关闭变速积分。
 * @return 本拍新增的积分贡献（U），由调用者决定是否累加。
 */
float Pid_VariableIntegralIncrement(float error, float ki, float dt, float low, float high);

/**
 * @brief 将外部前馈加入反馈控制请求。
 * @param[in] feedbackOutput 由反馈控制计算的输出，单位 U。
 * @param[in] ff 当前外部前馈，单位 U。
 * @return 叠加前馈后的请求（U），尚未限幅。
 */
float Pid_AddFeedforward(float feedbackOutput, float ff);

/**
 * @brief 对负测量值作滤波差分，使目标阶跃不直接进入微分项。
 * @param[in,out] state 本环独占的积分与微分历史，调用期间有效。
 * @param[in] measured 当前测量值，单位 E。
 * @param[in] dt 实际采样间隔，单位 s，须非负。
 * @param[in] filterS 微分低通时间常数，单位 s，零表示直通。
 * @return 负测量变化率（E/s），首拍为零。
 */
float Pid_DerivativeOnMeasurement(PidState *state, float measured, float dt, float filterS);

/**
 * @brief 首拍用测量值初始化，后续平滑反馈。
 * @param[in] measured 当前测量值，单位 E。
 * @param[in] previous 上拍滤波输出，与当前输入同单位。
 * @param[in] first 首拍传 true，用当前测量值初始化滤波。
 * @param[in] dt 实际采样间隔，单位 s，须大于零。
 * @param[in] tau 一阶低通时间常数，单位 s，零表示直通。
 * @return 本拍滤波反馈（E）。
 */
float Pid_FilterFeedback(float measured, float previous, bool first, float dt, float tau);

/**
 * @brief 对控制请求进行一阶低通滤波。
 * @param[in] request 本拍待平滑的输出请求，单位 U。
 * @param[in] previous 上拍滤波输出，与当前输入同单位。
 * @param[in] dt 实际采样间隔，单位 s，须大于零。
 * @param[in] tau 一阶低通时间常数，单位 s，零表示直通。
 * @return 本拍平滑输出（U）。
 */
float Pid_FilterOutput(float request, float previous, float dt, float tau);

/**
 * @brief 判断本拍是否分离积分，并按要求冻结或清零。
 * @param[in,out] integral 指向本环已有积分贡献（U），仅在触发分离并选择清零时改写。
 * @param[in] error 本拍目标减反馈，单位 E。
 * @param[in] threshold 触发分离的误差绝对值，单位 E，零关闭。
 * @param[in] clear 触发分离时 true 清零积分，false 保留已有积分。
 * @return true 表示应跳过本拍积分，false 表示可继续积分。
 */
bool Pid_SeparateIntegral(float *integral, float error, float threshold, bool clear);

/**
 * @brief 误差与积分反向时衰减旧积分。
 * @param[in] integral 当前积分贡献，单位 U。
 * @param[in] error 本拍目标减反馈，单位 E。
 * @param[in] rate 反向衰减率，单位 1/s，须非负。
 * @param[in] dt 实际采样间隔，单位 s，须非负。
 * @return 衰减后的积分起点（U）。
 */
float Pid_DecayIntegral(float integral, float error, float rate, float dt);

/**
 * @brief 对积分或输出进行对称限幅。
 * @param[in] value 待限幅数值，与 cap 同单位。
 * @param[in] cap 对称幅值上限，须非负，与待限幅量同单位。
 * @return 限制在 ±cap 内的值，与输入同单位。
 */
float Pid_Clamp(float value, float cap);

/**
 * @brief 根据含前馈的总请求决定是否接受候选积分。
 * @param[in] previous 尝试本拍增量前的积分贡献，单位 U。
 * @param[in] next 本拍经积分幅值限制的候选积分，单位 U。
 * @param[in] base 比例项、微分项及前馈之和，单位 U。
 * @param[in] error 本拍目标减反馈，单位 E。
 * @param[in] limit 本拍对称输出幅值上限，单位 U，须非负。
 * @return 本拍接受的积分贡献（U）。
 */
float Pid_ConditionalIntegral(float previous, float next, float base, float error, float limit);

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
                        float gain, float dt, float cap);

/**
 * @brief 按切换前的给定、比例和前馈反推积分初值。
 * @param[in] applied 本级限制后采用的给定，单位 U。
 * @param[in] proportional 切换时的比例项，单位 U。
 * @param[in] ff 当前外部前馈，单位 U。
 * @param[in] cap 对称幅值上限，须非负，与待限幅量同单位。
 * @return 用于切入闭环的积分初值（U）。
 */
float Pid_TrackIntegral(float applied, float proportional, float ff, float cap);

/**
 * @brief 完成一拍可选 PID 计算，保存供本拍外部回算使用的历史。
 * @param[in,out] s 调用方持有的独立控制环状态。
 * @param[in] cfg 本环只读的增益、积分上限及衰减配置。
 * @param[in] opt 本环只读优化选项。
 * @param[in] target 当前目标，与反馈同单位 E。
 * @param[in] feedback 本拍反馈，与目标同单位 E。
 * @param[in] dt 实际采样间隔，单位 s，须大于零。
 * @param[in] ff 当前外部前馈，单位 U。
 * @param[in] limit 本拍对称输出幅值上限，单位 U，须非负。
 * @return 本拍限幅后的输出（U）。输入或配置无效时返回零，并复位传入的有效状态。
 * @note 切换微分来源前须复位或调用 Pid_TrackOutput。
 */
float Pid_StepWithOptions(PidControl *s, const PidConfig *cfg, const PidOptions *opt,
                          float target, float feedback, float dt, float ff, float limit);

/**
 * @brief 仅一次接收最近一个计算周期最终提交的给定。
 * @param[in,out] s 调用方持有的独立控制环状态。
 * @param[in] applied 本拍已提交的最终指令（U），绝对值须在本拍输出上限内。
 * @return true 表示已处理；无待处理拍、给定非有限或超界时返回 false 并保留状态。
 */
bool Pid_ApplyOutputFeedback(PidControl *s, float applied);

/**
 * @brief 切换控制来源时预置积分并同步微分及滤波历史。
 * @param[in,out] s 调用方持有的独立控制环状态。
 * @param[in] cfg 本环只读的增益、积分上限及衰减配置。
 * @param[in] opt 本环只读优化选项。
 * @param[in] target 当前目标，与反馈同单位 E。
 * @param[in] feedback 本拍反馈，与目标同单位 E。
 * @param[in] ff 当前外部前馈，单位 U。
 * @param[in] applied 本级限制后采用的给定，单位 U。
 * @param[in] limit 本拍对称输出幅值上限，单位 U，须非负。
 * @return true 表示跟踪完成；无效输入返回 false 并保留原状态。
 */
bool Pid_TrackOutput(PidControl *s, const PidConfig *cfg, const PidOptions *opt,
                     float target, float feedback, float ff, float applied, float limit);

#endif
