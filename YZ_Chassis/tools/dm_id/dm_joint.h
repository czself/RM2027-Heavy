#ifndef YZ_DM_JOINT_H
#define YZ_DM_JOINT_H
#include <stdbool.h>
#include <stdint.h>

/* 与旧版联检记录兼容。所有时间均为相对于本轮起点的微秒数。 */
typedef struct {
    uint32_t count, first, last, gap, lo, hi, peak;
} DmWheelRecord;
typedef struct {
    uint32_t attempts, alst, txerr, other, timeout, peak_retry, last_terr_esr, max_us;
    uint32_t duration, overflow, non_wheel, invalid;
    DmWheelRecord wheel[8];
} DmJoint;
_Static_assert(sizeof(DmJoint) == 68 * 4, "joint format");

typedef enum { TX_REJECTED, TX_OK, TX_ARBITRATION, TX_ERROR, TX_TIMEOUT } DmTx;

/* 一次邮箱提交只计一种结果。只有已确认让出仲裁的读帧可以重排。 */
static inline bool dm_account_tx(volatile DmJoint *j, DmTx result, uint32_t esr, unsigned retry)
{
    ++j->attempts;
    switch (result) {
    case TX_OK: break;
    case TX_ERROR: ++j->txerr; j->last_terr_esr = esr; break;
    case TX_TIMEOUT: ++j->timeout; break;
    case TX_ARBITRATION:
        ++j->alst;
        if (retry >= 8) return false;
        if (j->peak_retry <= retry) j->peak_retry = retry + 1;
        return true;
    default: ++j->other; break;
    }
    return false;
}

static inline void dm_record_wheel(volatile DmJoint *j, unsigned id, unsigned dlc,
                                   uint32_t lo, uint32_t hi, uint32_t us)
{
    if (id < 0x201 || id > 0x208) { ++j->non_wheel; return; }
    if (dlc != 8 || (lo & 255u) >= 32) { ++j->invalid; return; } /* 13 位角度 */
    volatile DmWheelRecord *w = &j->wheel[id - 0x201];
    if (!w->count) w->first = us;
    else if (us - w->last > w->gap) w->gap = us - w->last;
    ++w->count;
    w->last = us;
    w->lo = lo;
    w->hi = hi;
    uint32_t rpm = ((lo >> 16) & 255u) * 256u + (lo >> 24);
    if (rpm >= 32768u) rpm = 65536u - rpm;
    if (rpm > w->peak) w->peak = rpm;
}
#endif
