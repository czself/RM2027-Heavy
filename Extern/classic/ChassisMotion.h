/** @file ChassisMotion.h @brief 板1底盘驱动专项的运动参数。 */
#ifndef RM2027_CHASSIS_MOTION_H
#define RM2027_CHASSIS_MOTION_H /*!< 专项运动参数头文件保护。 */

#include "Pid.h"

/*
 * 从这里改普通行驶手感，直接编辑下方数值，保留浮点数末尾的 f。
 *   按住后最终有多快       → TARGET_MPS
 *   按住后目标升得多快     → ACCEL_MPS2
 *   松键后目标降得多快     → DECEL_MPS2
 *   目标已稳定但轮速跟不上 → 本文件末尾 wheelSpeedPid
 * 例如想把目标调慢，可只将 TARGET_MPS 的 0.850f 改为 0.650f（m/s）。
 * 转子 rpm 是电机转速；raw 是 C620 电流指令码。目标值与实际地面速度可能不同。
 * 修改后在工程根目录运行 bash scripts/Python/check.sh，重新烧录 mc02_chassis_speed 后生效。
 */

/* 目标速度与加减速 */
#define TARGET_MPS      0.850f   /*!< 平移目标，m/s。调小则最终目标更慢；实际给定还受 RIM_MAX_MPS 约束。 */
#define ACCEL_MPS2      0.50f    /*!< 起步给定加速度，m/s²。调小则爬升更缓；从零到目标用时约为目标速度除以此值。 */
#define DECEL_MPS2      1.25f    /*!< 松开最后一个方向键后的给定减速度，m/s²。调大则目标下降更快。当前从 0.850 m/s 降到零约 0.68 s，实际停车时间还受制动能力影响。 */

/* 轮速反馈与死区 */
#define RPM_ALPHA       0.15f    /*!< 每帧新轮速的权重，取 (0,1]。接近 1 跟随更快，减小更平滑、滞后更大。 */
#define DEAD_IN_RPM     2.0f     /*!< 进入死区，rpm。目标与误差绝对值均小于此值时清 PID 历史；应小于 DEAD_OUT_RPM。 */
#define DEAD_OUT_RPM    3.0f     /*!< 退出死区，rpm。误差绝对值超过此值才恢复调节；与进入值拉开可减少边界反复切换。 */

/* 静摩擦前馈 */
#define FF_RAW          450.0f   /*!< 满额静摩擦前馈，raw。改变的是沿目标方向的附加指令，最终仍经过电流限幅。 */
#define FF_START_RPM    5.0f     /*!< 前馈渐入起点，rpm。目标幅值在此值以内时基础前馈为零；须小于 FF_FULL_RPM。 */
#define FF_FULL_RPM     15.0f    /*!< 前馈渐入终点，rpm。与起点间隔越大，渐入越缓；超过此值后才可能叠加起步助力。 */
#define FF_FADE_RPM     10.0f    /*!< 前馈渐退起点，rpm。沿目标方向的超速量超过此值开始撤前馈；须小于 FF_OFF_RPM。 */
#define FF_OFF_RPM      40.0f    /*!< 前馈渐退终点，rpm。超速量达到此值时基础前馈为零。 */

/* 起步助力与电流变化率 */
#define BOOST_RAW       350.0f   /*!< 起步额外补偿峰值，raw。设为零可单独观察基础前馈；仅在目标、欠速和低速条件同时满足时生效。 */
#define BOOST_END_RPM   30.0f    /*!< 起步助力撤完时的实测速度幅值，rpm，须大于零。值越小，助力退出得越早。 */
#define BOOST_ERROR_RPM 20.0f    /*!< 沿目标方向的欠速门槛，rpm。欠速超过此值才允许起步助力。 */
#define SLEW_RAW_PER_S  (300.0f / 0.004f) /*!< 指令变化率，raw/s。当前等效每 4 ms 最多变化 300 raw；同一周期内，值越小变化越缓。 */

/** @brief 四轮共用速度环标定，各轮独立保存历史。 */
static const PidConfig wheelSpeedPid = {
  .kp = 2.5f,                /*!< 比例，raw/rpm。相同误差下值越大，即时修正越强，也更容易振荡。 */
  .ki = 4.0f,                /*!< 积分，raw/(rpm·s)。相同持续误差下，值越大，积分累积越快。 */
  .kd = 0.015f,              /*!< 微分，raw·s/rpm。值越大，对误差变化越敏感，也更受噪声影响。 */
  .derivativeFilterS = 0.012f, /*!< 微分滤波时间常数，s。增大更平滑、跟随更慢；零表示不滤波。 */
  .integralLimit = 700.0f,   /*!< 积分项幅值上限，raw。只限制积分贡献，总指令另由 CURRENT_LIMIT 限制。 */
  .reverseDecayPerS = 10.0f  /*!< 反向积分衰减率，1/s。增大使旧积分消退更快；零关闭额外衰减。 */
};

#endif
