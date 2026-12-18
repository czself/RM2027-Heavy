#ifndef YZ_FIELD_TYPES_H
#define YZ_FIELD_TYPES_H

#include <stdbool.h>
#include <stdint.h>
#include "yz_cascade.h"
#include "yz_dm_window.h"

/* 仅本车 CAN1 的实车试验。默认配置不授予任何试验许可。 */
typedef enum { YZ_FIELD_NONE, YZ_PAIR_FREE, YZ_PAIR_LOAD, YZ_STEP_200, YZ_PAIR_UP_FIRST } YzFieldMode;

typedef struct {
    YzFieldMode mode;
    bool independent_cutoff, catch_checked, single_axes_checked;
    bool sync_checked, load_checked, support_checked;
    uint32_t watchdog[4];           /* 5..8 的 RID 9，本次上电须完全一致 */
    uint32_t watchdog_min_ms[4];   /* 多次实测最早退出，需覆盖 FC、复读和首帧间隔 */
    uint32_t watchdog_test_ms[4];   /* 实测失联退出时间上界，不能由 RID 推算 */
    uint32_t max_watchdog_ms;      /* 由实车断电、滑行和承托试验确定 */
    uint16_t rotor_trip_rpm, current_trip;
    uint8_t wheel_temp, dm_temp[4]; /* 5..8，限制 MOS 和绕组中较热者 */
    float torque_trip_nm[4], speed_trip_radps[4];
    float clearance_rad;           /* 两侧软限位内的附加余量 */
    float pair_travel_rad;         /* 双腿试验首程的角度幅值 */
    float return_margin_rad;       /* 仅先上收档，回程终点相对起点仍留出的上收角 */
    float hold_drift_rad, load_min_nm[2], unload_max_nm[2];
    float release_span_rad[2]; /* 实测回落可卸载区，从终点向外量 */
    float assist_limit_nm[2], assist_rate_nmps[2]; /* 仅受载时的有界补偿，0/0 关闭 */
    uint32_t hold_ms, phase_ms, total_ms;
    float max_lateral_m, max_yaw_rad;
} YzFieldLimits;

/* mask 的位 0..3 对应 5..8。仅完成整批请求才产生 receipt。 */
typedef enum {
    YZ_BATCH_NONE, YZ_BATCH_REG, YZ_BATCH_OFF_POLL, YZ_BATCH_ENABLE,
    YZ_BATCH_ON_POLL, YZ_BATCH_CONTROL, YZ_BATCH_DISABLE, YZ_BATCH_STOP_POLL
} YzBatch;
typedef struct {
    YzBatch kind;
    uint32_t stamp_ms;
    uint8_t mask;
} YzReceipt;

typedef struct {
    uint32_t begin_ms, phase_begin_ms, steady_ms, suspect_ms;
    YzDmWindow still[4];
    float before_off[4];
    YzEncoder before_off_wheels[4];
    YzEncoder pair_wheels[4]; /* 双腿试验预检起点，带电反馈不能覆盖 */
    float pair_tracks[2];      /* 首次失能查询的位置 */
    float origin[2], turnaround[2], frozen[2], stroke_peak[2], lateral_m, yaw_rad;
    uint8_t check_step, quiet_rounds, stop_round, ack_mask, missed_fd;
    bool complete, engaged, closing, disabled, stopped, reconfirm, confirm_armed;
    bool guide_observed, rear_observed, load_observed, past_edge;
} YzFieldState;

static inline bool yz_pair_unloaded(YzFieldMode mode)
{
    return mode == YZ_PAIR_FREE || mode == YZ_PAIR_UP_FIRST;
}

static inline bool yz_pair(YzFieldMode mode)
{
    return yz_pair_unloaded(mode) || mode == YZ_PAIR_LOAD;
}

static inline float yz_pair_direction(YzFieldMode mode, bool returning)
{
    const float outward=mode==YZ_PAIR_UP_FIRST ? 1.f : -1.f;
    return returning ? -outward : outward;
}
#endif
