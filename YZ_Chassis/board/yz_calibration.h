#ifndef YZ_CALIBRATION_H
#define YZ_CALIBRATION_H

/* YZ 实车标定表。先在 cboard_yz_chassis 监听，校验方向、减速比、独占命令组
 * 和实车可用电流。只在核实后将相应开关置 1。仿真有独立的虚拟设备表。 */
#define YZ_WHEELS_VERIFIED 0
#define YZ_STEP_VERIFIED   0
#if YZ_STEP_VERIFIED && !YZ_WHEELS_VERIFIED
#error "Verify the four wheel channels before the step actuators"
#endif

/* 2026-12-16，实车逐轮被动核对后，架空和落地短测均通过进退、左右转。
 * 尚未标定连续运行的供电功率和轮地参数。 */
#define YZ_WHEEL_BUS 1
#define YZ_FR_SIGN  (-1)
#define YZ_FL_SIGN   1
#define YZ_RL_SIGN   1
#define YZ_RR_SIGN  (-1)

/* 首次标定后的平地控制沿用四轮 RAM 短测的给定上限。转速是转子给定，
 * 电流是 C620 指令原始值，均不代表实测峰值。独立于仿真配置。 */
#define YZ_DRIVE_MPS        0.18f
#define YZ_DRIVE_RADPS      0.40f
#define YZ_DRIVE_ACCEL_MPS2 0.90f
#define YZ_DRIVE_ACCEL_RADPS2 2.0f
#define YZ_DRIVE_ROTOR_RPM  430.0f
#define YZ_DRIVE_CURRENT    980.0f

/* 四轮角度 P 外环的离线起始值，按 CAN ID 1..4 独立调。
 * 每组为 Kp (1/s) 和最大转速修正 (输出轴 rad/s)。只在控制版使用。 */
#define YZ_WHEEL_LOOPS {{8.0f,.25f}, {8.0f,.25f}, {8.0f,.25f}, {8.0f,.25f}}
/* 两侧履带对应 5、6，后腿对应 7、8。零值表示实车尚未核验。
 * 回绕周期要实测，不能只用 2*PMAX。实车表不能使用仿真惯量代入。 */
#define YZ_TRACK_LOOPS {{0,0}, {0,0}}
#define YZ_TRACK_WRAP_RAD {0,0}
#define YZ_LEG_ANGLE_KP {0,0}

/* 由四轮供电支路实测拟合。变量定义见 motion/yz_power.h，不能直接套用仿真值。 */
#define YZ_WHEEL_IDLE_W   0.0f
#define YZ_WHEEL_MOTION_W 0.0f
#define YZ_WHEEL_COPPER_W 0.0f

/* CAN1 改号后逐台回读。每行填 bus、CAN_ID、安装符号、Master ID、
 * {PMAX, VMAX, TMAX}。量程用于收发编码。安装符号 0 表示待测，禁止输出。
 * Master ID 0 是有效读数。共享 0 须另行核对逐台控制回包时序。
 * 四台均读回模式 1。以下增益仍待标定，不会把仿真值带入实车。 */
#define YZ_TRACK_MODE DM_MODE_MIT
#define YZ_LEG_MODE   DM_MODE_MIT
#define YZ_TRACK_KD   0.0f
#define YZ_LEG_KP     0.0f
#define YZ_LEG_KD     0.0f
#define YZ_ZERO_MASTER_VERIFIED 0  /* 未验证每个 4 ms 周期四次独立应答，不允许共享 */
#define YZ_TRACK_LEFT  { {1, 5, 0}, 0, {12.5f, 30.0f, 10.0f} }
#define YZ_TRACK_RIGHT { {1, 6, 0}, 0, {12.5f, 30.0f, 10.0f} }
/* 后腿另填电机零偏、曲柄最小角和最大角，单位 rad。 */
#define YZ_LEG_LEFT    { { {1, 7, 0}, 0, {12.5f, 10.0f, 28.0f} }, 0, 0, 0 }
#define YZ_LEG_RIGHT   { { {1, 8, 0}, 0, {12.5f, 10.0f, 28.0f} }, 0, 0, 0 }
#define YZ_TRACK_MAX_RADPS 0.0f
#define YZ_LEG_RATE_RADPS  0.0f
#define YZ_HOME_RAD        0.0f  /* 实测回收角，核对曲柄与底板的间隙 */
#define YZ_TRANSFER_M      0.0f  /* 卸载确认后再走的距离，实测时计入滑行 */
#define YZ_CONTACT_NM      0.0f
#define YZ_RELEASE_NM      0.0f
/* 根据实测跟随误差和空载噪声确定。0 表示未标定。 */
#define YZ_LEG_LAG_RAD     0.0f
#define YZ_TRACK_LAG_RADPS 0.0f
#define YZ_LAG_MS          0u
#endif
