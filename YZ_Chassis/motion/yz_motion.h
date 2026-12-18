#ifndef YZ_MOTION_H
#define YZ_MOTION_H

#include "yz_chassis.h"
#include "yz_radio.h"
#include "yz_power.h"
#if YZ_CHASSIS_IMU
#include "yz_imu.h"
#endif

enum { YZ_TICK_MS = 4 }; /* 上层 250 Hz，电流/位置命令均用实际时间差限速。 */
typedef enum {
    YZ_LOCKED, YZ_READY, YZ_STARTING, YZ_DRIVE, YZ_MANUAL, YZ_WAIT,
    YZ_SEEK, YZ_LIFT, YZ_CROSS, YZ_SETTLE, YZ_CONFIRM, YZ_RETRACT,
    YZ_EXIT, YZ_LEVEL, YZ_VERIFY, YZ_DONE, YZ_FAULT,
    YZ_PREFLIGHT, YZ_REFRESH, YZ_PAIR_WAIT, YZ_PAIR_EXTEND, YZ_PAIR_HOLD,
    YZ_PAIR_CONFIRM, YZ_PAIR_RETURN, YZ_PAIR_SETTLE, YZ_DISABLING
} YzStage;

typedef enum {
    YZ_OK, YZ_CONFIG, YZ_LINK, YZ_INTERLOCK, YZ_NO_LEGS, YZ_START_TIMEOUT,
    YZ_POSE, YZ_SKEW, YZ_TIMEOUT, YZ_TRAVEL, YZ_CONTROL, YZ_TRANSPORT, YZ_DM_FAULT, YZ_POWER,
    YZ_LEG_LAG, YZ_TRACK_LAG, YZ_CONTACT, YZ_WHEELS_MISSING, YZ_RX_FAULT,
    YZ_PROTECTION, YZ_LOAD, YZ_SUPPORT, YZ_REPLY, YZ_UNCONFIRMED
} YzReason;

typedef struct {
    YzPowerModel wheel_power;
    float speed_mps, yaw_radps, accel_mps2, yaw_accel_radps2;
    float crawl_mps, crawl_accel_mps2, pulley_radps, transfer_m;
    float contact_nm, release_nm;  /* 悬空噪声 < 卸载门限 < 接触门限，必须实测 */
    float skew_rad, home_rad; /* 回收角必须实测，严禁用理论等高角 */
    float leg_lag_rad, track_lag_radps; /* 相对上周期限速后给定的容许误差 */
    uint32_t lag_ms;
} YzTuning;

typedef struct {
    YzChassis core;
    YzTuning tune;
    YzPowerReport power;
    YzStage stage;
    YzReason reason;
    YzSwitch mode, height;
    ChassisVelocity_TypeDef body;
    float raised[3], support[3]; /* 几何角，SC 上、中、下 */
    float target[YZ_SIDES], distance_m, pulley_radps;
    float peak_distance_m, loaded_m;
    float stop_start_m, stop_left_m, stop_yaw_rad;
    uint32_t last_ms, guard_ms, breaks, stage_ms, dwell_ms;
    uint32_t pauses, stick_events, lost;
    uint32_t sample_ms[WHEEL_COUNT + 2 * YZ_SIDES], dwell_start_ms;
    uint32_t track_ms[YZ_SIDES], leg_ms[YZ_SIDES], load_ms, track_split_ms;
    uint8_t lagged_dm, missing_wheels;  /* 缺轮位图，bit0..3 对应右前、左前、左后、右后 */
    bool paused, confirmed_down, free_running, settled, lift_wait_tracks;
    bool sd_was_up, dwelling, recheck_stop;
    YzFieldState field;
#if YZ_CHASSIS_IMU
    YzImu imu;
#endif
} YzMotion;

#if YZ_CHASSIS_IMU
void yz_motion_imu(YzMotion *m, uint32_t now, const YzImuSample *sample,
                   const YzRadio *rc, const YzFeedback *fb);
#endif

YzTuning yz_tuning_defaults(void);
bool yz_motion_init(YzMotion *m, const YzConfig *cfg, const YzTuning *tune);
YzStage yz_motion_tick(YzMotion *m, uint32_t now, const YzRadio *rc, YzFeedback *fb);
void yz_motion_abort(YzMotion *m, uint32_t now, YzReason reason);
/* 内部阶段切换共用的里程和连续样本清理。 */
void yz_motion_enter(YzMotion *m, YzStage stage);
const char *yz_stage_name(YzStage stage);
float yz_step_height(YzSwitch selection);
#endif
