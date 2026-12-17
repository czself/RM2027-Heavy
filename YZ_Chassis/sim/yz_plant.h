#ifndef YZ_PLANT_H
#define YZ_PLANT_H
#include "yz_frames.h"

typedef struct {
    int ch[4];              /* CH1..CH4 去掉中心值，便于构造遥控输入 */
    YzSwitch sb, sc;
    bool sa, sd;
    uint8_t flags;
} YzPilot;

typedef struct {
    float rpm[WHEEL_COUNT], q[2], qdot[2], pulley[2], torque[2];
    float rotor_counts[WHEEL_COUNT], track_angle[YZ_SIDES];
    bool enabled[4];
    int current[WHEEL_COUNT];
    ChassisVelocity_TypeDef speed;
    float x, y, yaw;        /* 平地位姿，台阶时 x 为前轴到棱边的有符号水平距离 */
    float height, front_z, rear_z, rear_x, guide_x, guide_gap, pitch;
    float top_speed, max_skew, peak_current;
    bool touching, crossed, guide_supported, rolled;
} YzPlant;

typedef struct {
    YzMotion motion;
    YzRadio radio;
    YzFeedback fb;
    CAN_HandleTypeDef bus[2];
    YzDevices devices;
    YzPilot pilot;
    YzPlant plant;
    YzPreview frames;
    uint32_t now, ticks;
    /* 故障注入只改变链路或仿真对象，不改动控制器内部状态。 */
    bool mute_radio, no_ack, no_contact, high_load;
    uint8_t mute_wheel;     /* C620 ID 1..4 */
    bool stuck_leg, stuck_both, stalled, loose_track;
    bool stall_track, one_contact;
    uint8_t stuck_wheel;    /* 仅卡住一个 C620，1..4 */
    float wheel_load[WHEEL_COUNT]; /* 独立的反向负荷，折算为电流指令原始值 */
    float leg_load_nm[YZ_SIDES];  /* 曲柄几何正向的外部力矩，仅用于仿真 */
    uint8_t mute_dm;        /* 5..8 之一，单台反馈中断 */
    float wheel_grip;
    /* 只改模拟车身角速度，轮编码器仍取各自的转子速度。 */
    float yaw_disturbance_radps, gyro_bias_radps;
    bool imu_present, imu_dropout;
    float resistance_nm;    /* 接触时折算到每侧 4310 输出轴的阻力矩，只用于仿真 */
} YzSim;

bool yz_sim_init(YzSim *s, uint8_t groups, float height);
/* 保留速度环基线作对照。此入口只向主机模型提供虚拟标定。 */
bool yz_sim_cascade(YzSim *s, uint8_t groups, float height);
void yz_sbus(const YzPilot *pilot, uint8_t packet[ET08_FRAME_BYTES]);
bool yz_sim_tick(YzSim *s);
bool yz_sim_support(const YzPlant *plant);
#endif
