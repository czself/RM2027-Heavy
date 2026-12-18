#ifndef YZ_CONTROL_H
#define YZ_CONTROL_H

#include "motion/yz_frames.h"
#include "motion/yz_imu.h"

/* 仅控制任务读写。中断和其他任务通过队列传值。 */
typedef struct {
    YzMotion motion;
    YzDevices devices;
    YzFeedback feedback;
    YzRadio radio;
    uint32_t last_ms, ticks, tx_errors, rx_errors;
    uint32_t last_fault_ms, last_reason, last_axis, last_stalled;
} YzControl;

typedef struct {
    YzFrame frame;
    uint32_t received_ms;
} YzRxFrame;

/* 保持原来的前 19 个调试字。读写状态不作为控制输入。 */
typedef struct {
    uint32_t ms, initialized, groups, cascade, stage, reason, wheel_mask;
    uint32_t radio_frames, active, trips, tx_errors;
    uint32_t rejected_angles[WHEEL_COUNT];
    uint32_t last_fault_ms, last_reason, last_axis, last_stalled;
    uint32_t ticks, rx_errors, imu_mode;
} YzDriveStatus;

extern volatile YzDriveStatus yz_standalone_status;
extern volatile YzPreview yz_last_preview;
bool yz_control_init(YzControl *c, CAN_HandleTypeDef *can1, CAN_HandleTypeDef *can2);
void yz_control_receive(YzControl *c, const YzRxFrame *item);
/* 每毫秒维护在途帧。返回 true 时取一次新遥控快照，依次执行 step 与 commit。 */
bool yz_control_poll(YzControl *c, uint32_t now, uint32_t rx_errors, bool bus_off);
void yz_control_step(YzControl *c, uint32_t now, const YzRadio *radio, const YzImuSample *imu);
void yz_control_commit(YzControl *c, uint32_t now, uint32_t rx_errors, bool bus_off);
#endif
