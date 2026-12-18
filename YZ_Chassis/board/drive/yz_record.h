#ifndef YZ_RECORD_H
#define YZ_RECORD_H
#include "yz_link.h"

/* 独立的只写观测区，绝不读取此结构作为运动许可。小端 F407。 */
enum { YZ_LOG_MAGIC=0x595a5331, YZ_EVENTS=128, YZ_LEG_FRAMES=7800 };
enum { YZ_RECORDING=1, YZ_CONTROL_DONE=2, YZ_INTERRUPTED=3 };
typedef struct {
    uint32_t us, stage, reason, flags, batch, ack;
    int32_t distance_um, loaded_um;
} YzEvent;
typedef struct {
    uint32_t us;
    uint8_t bytes[8];
} YzLegRx;
typedef struct {
    uint32_t magic, size, mode, serial, begin_ms, state, elapsed_us, ticks;
    uint32_t stage, reason, flags, events, frames, peak_us, axis, errors;
    uint32_t watchdog[4], gap_us[2], trip, missed_fd;
    YzEvent event[YZ_EVENTS];
    YzLegRx rx[YZ_LEG_FRAMES];
} YzRecord;
_Static_assert(sizeof(YzRecord)==97792, "F407 step log ABI");
extern volatile YzRecord yz_step_log;
void yz_record_tick(const YzMotion *m,const YzFeedback *fb,uint32_t cyc,uint32_t longest_us);
void yz_record_leg(const YzFrame *f,uint32_t cyc);
#endif
