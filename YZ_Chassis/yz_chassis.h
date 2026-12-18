#ifndef YZ_CHASSIS_H
#define YZ_CHASSIS_H

#include "yz_geometry.h"
#include "yz_cascade.h"
#include "yz_tuning.h"
#include "yz_field_types.h"
#include "Chassis_SpeedControl.h"
#include "DM_ControlMode.h"
#include <stdint.h>

/* 麦轮沿用 WheelIndex_TypeDef：右前、左前、左后、右后。履带/后腿按左、右。 */
typedef enum { YZ_LEFT, YZ_RIGHT, YZ_SIDES } YzSide;
enum { YZ_WHEELS = 1, YZ_TRACKS = 2, YZ_LEGS = 4, YZ_ALL = 7 };
/* C620 指令、反馈保护阈值。电流为原始码，转速为转子 rpm，温度为 °C。 */
enum { YZ_CURRENT_MAX = 980, YZ_CURRENT_TRIP = 1650, YZ_TEMP_TRIP = 55,
       YZ_RPM_TRIP = 620, YZ_FAST_TRIP = 1850 };

typedef struct {
    uint8_t bus;        /* 1 或 2，0 表示未接线 */
    uint8_t id;         /* C620 ID 或达妙 CAN_ID */
    int8_t sign;        /* 实测正向 ±1，不包括履带外啮合反向 */
} YzMotor;

typedef struct {
    YzMotor motor;
    uint16_t master_id;
    DM_MITRangeTypeDef range; /* 从实际驱动器读取，供 MIT 编码和反馈解码 */
} YzDm;

typedef struct {
    YzDm dm;
    float zero_rad;      /* 电机角 = zero_rad + sign * 曲柄几何角 */
    float min_rad, max_rad;  /* 实测允许的曲柄角区间 */
} YzLeg;

/* 模式必须与驱动器寄存器一致。配置本身不会写寄存器。 */
typedef struct {
    DM_ControlModeTypeDef track_mode, leg_mode;
    float track_kd, leg_kp, leg_kd;  /* 仅 MIT 使用。履带 Kp 和前馈转矩为零。 */
    bool serial_master_zero;  /* 仅适用于已核对的 MIT 一问一答，响应帧 ID 均为 0 */
} YzDmControl;

typedef struct {
    bool enabled;
    YzPhaseTune wheel[WHEEL_COUNT], track[YZ_SIDES];
    float track_wrap_rad[YZ_SIDES]; /* 反馈的实际回绕周期，不能由最大量程推定 */
    float leg_kp[YZ_SIDES];         /* 角度误差到速度目标，1/s */
} YzCascadeTune;

typedef struct {
    uint8_t groups;     /* 已核对的组，可仅启用麦轮。零表示仅观察。 */
    bool wheel_current_only; /* 本车低速独立驾驶，逐轮限流，不使用功率估算 */
    bool sc_speed; /* 仅独立驾驶 ET08 版使用 SC 变速 */
    MecanumWheel_InitTypeDef geometry;
    float wheel_reduction, max_rotor_rpm;
    Chassis_SpeedControl_InitTypeDef wheel_pi;
    YzMotor wheel[WHEEL_COUNT];
    YzDm track[YZ_SIDES];
    YzLeg leg[YZ_SIDES];
    YzDmControl dm;
    YzCascadeTune loops;
    float max_track_radps;     /* 4310 输出轴 */
    float leg_rate_radps;      /* 4340 输出轴 */
    uint32_t command_ms, feedback_ms, max_step_ms;
    YzFieldLimits field;
} YzConfig;

typedef struct {
    uint32_t stamp_ms;
    uint8_t groups;            /* 0 为明确停车，切换组先发一次停车 */
    bool estop;
    bool capture_legs;         /* 暂停首拍把后腿斜坡原点切到实测位置 */
    ChassisVelocity_TypeDef body;
    float pulley_radps[YZ_SIDES]; /* 左右大带轮，前进为正 */
    float crank_rad[YZ_SIDES];    /* 左右曲柄的几何角 */
    bool support_load, freeze_support, release_support[YZ_SIDES];
} YzCommand;

typedef struct {
    uint32_t stamp_ms;
    bool valid, fault;
    uint8_t dm_status;       /* 0 失能、1 正常，保留驱动器原始状态 */
    uint8_t mos_temp, rotor_temp;
    float speed;            /* M3508 转子 rpm，达妙输出轴 rad/s */
    float position_rad, torque_nm; /* 达妙输出轴，均未乘安装符号 */
} YzSample;

typedef struct {
    YzSample wheel[WHEEL_COUNT], track[YZ_SIDES], leg[YZ_SIDES];
    YzEncoder encoder[WHEEL_COUNT];
    uint8_t dm_trip; /* 锁存首次异常帧的状态和非零设备号，显式停车才清除 */
    uint8_t wheel_trip; /* 低速版越限位图，bit0..3 为轮位 1..4 */
    uint32_t rejected_angles[WHEEL_COUNT]; /* 未刷新时间戳的异常帧数 */
    int16_t wheel_current[WHEEL_COUNT]; /* 最近可信的 C620 实际电流原始值 */
    YzReceipt receipt;
    uint8_t fd_replies; /* 单批失能响应，不能替代整批确认 */
} YzFeedback;

typedef enum {
    YZ_UNCONFIGURED, YZ_INVALID_CONFIG, YZ_NEED_STOP, YZ_IDLE, YZ_RUNNING,
    YZ_ESTOP, YZ_COMMAND_LOST, YZ_FEEDBACK_LOST, YZ_MOTOR_FAULT,
    YZ_BAD_COMMAND, YZ_STEP_OVERRUN, YZ_LEG_LIMIT, YZ_ANGLE_FAULT
} YzState;

typedef struct {
    uint8_t active; /* 位为 0 表示停用，特别是后腿不得把 0 rad 当作停车命令 */
    float rotor_rpm[WHEEL_COUNT];
    int16_t current[WHEEL_COUNT];   /* C620 原始单位 */
    float track_radps[YZ_SIDES], leg_rad[YZ_SIDES]; /* 驱动器坐标 */
    float leg_wire_rad[YZ_SIDES], leg_wire_radps[YZ_SIDES]; /* MIT 串级分配 */
    float leg_assist_nm[YZ_SIDES]; /* 电机坐标系，仅标定后的受载阶段 */
    int32_t neutral_ms[YZ_SIDES];  /* MIT 零速时，上、下中央码累计时间差 */
    ChassisVelocity_TypeDef measured; /* 平地轮速反算 */
} YzOutput;

typedef struct {
    YzConfig cfg;
    YzState state;
    YzOutput out;
    Chassis_SpeedControl_HandleTypeDef pi[WHEEL_COUNT];
    YzAxis wheel_axis[WHEEL_COUNT], track_axis[YZ_SIDES], leg_axis[YZ_SIDES];
    uint8_t angle_fault_id;
    uint8_t stalled_id; /* 区别持续不跟随与角度数据错误 */
    float drive_limit_rpm; /* 实时给定上限，换档时平滑过渡 */
    uint32_t last_ms, barrier_ms, last_command_ms;
} YzChassis;

/* 所有接口由同一任务调用。初始化复制配置，修改接线后需要重新初始化。 */
bool yz_config_defaults(YzConfig *cfg);
/* 用本次四轮反馈反解车速。调用者另行核验时间戳。 */
bool yz_measure_wheels(const YzConfig *cfg, const YzFeedback *fb, ChassisVelocity_TypeDef *body);
YzState yz_init(YzChassis *chassis, const YzConfig *cfg);
YzState yz_step(YzChassis *chassis, uint32_t now_ms,
                const YzCommand *cmd, const YzFeedback *feedback);
#endif
