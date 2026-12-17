#ifndef YZ_TUNING_H
#define YZ_TUNING_H

/* 平地行驶参数。实车安装与后腿标定见 board/yz_calibration.h。
 * yz_chassis.h 的反馈保护阈值独立于给定，不能随调参自动升高。 */

/* ET08 三档的车体给定。左杆平移单位 m/s，右杆转向单位 rad/s。
 * SC 下档亦供普通未扩速目标使用。转速上限为电机转子 rpm。 */
#define YZ_DRIVE_MPS           0.18f
#define YZ_DRIVE_RADPS         0.40f
#define YZ_MID_MPS             0.36f
#define YZ_MID_RADPS           0.80f
#define YZ_FAST_MPS            0.60f
#define YZ_FAST_RADPS          1.20f
enum { YZ_RPM_MAX = 430, YZ_MID_RPM = 870, YZ_FAST_RPM = 1450 };
#define YZ_DRIVE_ACCEL_MPS2    0.90f
#define YZ_DRIVE_ACCEL_RADPS2  2.00f

/* 四轮外环按 C620 ID 1..4 排列，每组为角度 Kp (1/s) 与最大输出轴修正 (rad/s)。
 * 速度内环以转子 rpm 为反馈，四轮各自维护积分。电流是 C620 指令原始值。 */
#define YZ_WHEEL_LOOPS       {{8.0f,.25f}, {8.0f,.25f}, {8.0f,.25f}, {8.0f,.25f}}
#define YZ_WHEEL_SPEED_KP      3.0f
#define YZ_WHEEL_SPEED_KI     12.0f
#define YZ_WHEEL_I_LIMIT     700.0f
#define YZ_DRIVE_CURRENT     980.0f

/* IMU 航向外环与角速度内环。修正量叠加到遥控斜坡之后。 */
#define YZ_HEADING_KP          2.60f
#define YZ_YAW_RATE_KP         0.30f
#define YZ_YAW_RATE_KI         0.80f
#define YZ_YAW_I_MAX_RADPS     0.08f
#define YZ_YAW_TRIM_RADPS      0.18f
#define YZ_YAW_SLEW_RADPS2     0.90f
#endif
