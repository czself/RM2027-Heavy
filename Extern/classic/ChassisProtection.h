/** @file ChassisProtection.h @brief 板1底盘驱动专项的保护阈值。 */
#ifndef RM2027_CHASSIS_PROTECTION_H
#define RM2027_CHASSIS_PROTECTION_H /*!< 专项保护阈值头文件保护。 */

/*
 * 查停车原因时，从面板 reason 找到下面的一组。日常改速度看 ChassisMotion.h。
 *   timeout / timing / feedback → 指令有效期、调度间隔、反馈帧龄与时差
 *   overcurrent / wheel_limit   → 反馈电流、温度和转子速度边界
 *   stall / reverse             → 持续堵转、反馈方向持续相反
 *   brake_limit                 → 松键制动超时
 * 时间常量单位为 µs，1000 µs = 1 ms。这里记录固件判据，实车额定边界另需硬件依据。
 */

/* 解锁与指令有效期 */
#define ARM_US          3000000U /*!< 解锁后等待驱动的最长时间，µs。 */
#define STILL_US        300000U  /*!< 解锁前四轮连续静止时间，µs。 */
#define STILL_RPM       10       /*!< 解锁前静止判据，转子 rpm。 */
#define COMMAND_US      100000U  /*!< 电脑指令有效期，µs，到期重新锁定。 */
#define REPLY_US        60000U   /*!< 单份当前报告回包年龄上限，µs，比 20 ms 报告周期多 40 ms 传输余量。 */

/* 反馈新鲜度与调度间隔 */
#define FRESH_US        30000U   /*!< 单轮帧龄允许的最大值，µs，超过时锁定。 */
#define SKEW_US         4000U    /*!< 解锁及等待起步时同组四轮允许的最大时间差，µs。 */
#define MAX_STEP_US     5000U    /*!< 板级轮询间隔上限，µs。 */

/* 电流、温度与转速边界 */
#define CURRENT_LIMIT   6000.0f  /*!< 欠压排查档每轮电流指令上限，raw，约 7.32 A。 */
#define CURRENT_MARGIN  500.0f   /*!< 电调反馈过流门槛相对指令限幅的余量，raw。 */
#define OVERCURRENT_US  100000U  /*!< 反馈过流持续时间上限，µs。 */
#define DERATE_TEMP_C   55U      /*!< 单轮达到此温度时该轮目标转速减半，℃。 */
#define MAX_TEMP_C      80U      /*!< 任一轮反馈温度达到此值停止驱动，℃。 */
#define MAX_RPM         2300     /*!< 单轮实测转子转速绝对值达到此值即停机，rpm。相对 1027 rpm 满目标保留约 1273 rpm 反馈余量。 */
#define RIM_MAX_MPS     0.850f   /*!< 本轮测试的轮缘给定上限，m/s。平移与旋转组合也受此限制。实测超速由 MAX_RPM 单独判断。 */
#define TARGET_BOUND_RPM 3000.0f /*!< 内部目标上限及编码器连续性估算上界，转子 rpm。 */

/* 堵转与反向检测 */
#define STALL_US        2000000U /*!< 连续高电流且低速的最长时间，µs。 */
#define STALL_RPM       5.0f     /*!< 堵转要求滤波转速绝对值低于此值，转子 rpm。 */
#define STALL_RATIO     0.95f    /*!< 输出达到限流的此比例才累计低速时间。 */
#define REVERSE_REF_RPM 60.0f    /*!< 方向检查的目标转子转速门槛，rpm。 */
#define REVERSE_HOLD_US 400000U  /*!< 目标明确后滤波转速持续反向的最长时间，µs。 */
#define REVERSE_RATIO   0.5f     /*!< 反向反馈幅值与目标幅值的比值门槛。 */

/* 制动与停稳判定 */
#define BRAKE_LIMIT     750.0f   /*!< 松键后仅允许与实际转向相反的制动，raw。 */
#define BRAKE_US        1500000U /*!< 受控停车的最长时间，µs，到期强制清零。 */
#define SETTLE_US       150000U  /*!< 停车时四轮连续停稳时间，µs。 */
#define SETTLE_RPM      (0.05f * (3591.0f / 187.0f) * 9.549296586f) /*!< 轮轴 0.05 rad/s 对应的转子 rpm。 */

#endif
