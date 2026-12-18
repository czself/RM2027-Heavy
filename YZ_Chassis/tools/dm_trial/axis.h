#ifndef YZ_AXIS_H
#define YZ_AXIS_H
#include "trial.h"

/* 仅编译时提供现场核对过的一次试验配置。没有调试器写入的解锁字。 */
typedef struct {
    DmTrialLimits limits;
    bool cutoff_checked, watchdog_checked, supported, clearance_checked;
    uint32_t earliest_ms, latest_ms, safe_exit_ms;
} AxisSetup;
void dm_axis_run(const AxisSetup *setup, void (*drain)(void), uint32_t wheel_epoch);
#endif
