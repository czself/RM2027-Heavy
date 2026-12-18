#ifndef YZ_DM_TRIAL_H
#define YZ_DM_TRIAL_H
#include "yz_can.h"
#include "yz_radio.h"
#include "yz_dm_window.h"

/* 单台达妙架空短测。无电流组帧、寄存器写入或 CAN 驱动。
 * 位置、位移和速度都在该电机输出轴坐标系中，角度单位 rad。 */
typedef struct {
    uint8_t id, temp_limit;
    uint32_t timeout_raw, duration_ms;
    float lower, upper, travel, max_speed, trip_nm, kp, kd;
    int direction;
} DmTrialLimits;

typedef struct {
    uint32_t now, timeout_raw;
    YzRadio rc;
    YzSample motor[4]; /* CAN1 5..8，使用原始 dm_status，失能也可采样 */
    uint8_t motor_id[4]; /* 实际反馈载荷中的来源号，不能用期望值填充 */
    bool bus_ok, wheels_still, independent_stop_ok, timeout_verified;
} DmTrialInput;

typedef enum {
    DM_TRIAL_LOCKED, DM_TRIAL_WAIT_SA, DM_TRIAL_WAIT_HOLD,
    DM_TRIAL_STARTING, DM_TRIAL_MOVING, DM_TRIAL_STOPPING, DM_TRIAL_DONE
} DmTrialStage;

typedef enum {
    DM_END_NONE, DM_END_TRAVEL, DM_END_TIME, DM_END_SA, DM_END_HOLD,
    DM_END_INPUT, DM_END_FEEDBACK, DM_END_DIRECTION, DM_END_BOUND, DM_END_BUS
} DmTrialEnd;

typedef struct {
    DmTrialLimits limits;
    DmTrialStage stage;
    DmTrialEnd end;
    uint32_t last, start, stamp, breaks, lost, pauses, sticks;
    float origin, track_step;
    uint32_t enable_ms, stop_ms, still_samples;
    bool enable_sent;
    YzDmWindow still;
    YzDmWindow other_leg;
    uint16_t leg_peak_code;
    bool stop_sent, disabled_confirmed, still_confirmed;
} DmTrial;

/* 只在本地选择一轴，启动时要求 SA 和 SD 都在下位。没有默认出力值。 */
bool dm_trial_begin(DmTrial *trial, const DmTrialLimits *limits, const DmTrialInput *in);
/* 使能与失能都以邮箱 TXOK 为准。直接回包不能代替下一轮独立刷新。 */
bool dm_trial_enable_sent(DmTrial *trial, const YzFrame *sent, uint32_t tx_ms);
bool dm_trial_stop_sent(DmTrial *trial, const YzFrame *sent, uint32_t tx_ms);
/* 接收层在收到独立查询的新回包后调用。不会生成或发送控制命令。 */
bool dm_trial_check_stop(DmTrial *trial, const DmTrialInput *in);
/* 返回 true 时只有一帧。调用者负责实际发送与错误上报，不能缓存或重放。 */
bool dm_trial_tick(DmTrial *trial, const DmTrialInput *in, YzFrame *frame);
#endif
