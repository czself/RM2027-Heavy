#ifndef YZ_WHEEL_TRIAL_REPORT_H
#define YZ_WHEEL_TRIAL_REPORT_H
#include "bench.h"
#include <stddef.h>
#include <stdint.h>
#ifdef YZ_TRIAL_CASCADE
enum { LOG_ID = 0x595a4632u, RECORDS = 650, RECORD_BYTES = 48 };
#else
enum { LOG_ID = 0x595a4631u, RECORDS = 750, RECORD_BYTES = 40 };
#endif
typedef struct {
    uint32_t ms, stage;
    int16_t set[4], cmd[4], rpm[4], current[4];
#ifdef YZ_TRIAL_CASCADE
    int16_t error_urad[4];
#endif
} Record;
typedef struct {
    uint32_t id, ms, gate, stage, reason, eligible, faults, phase;
    uint32_t good, bad, lost, breaks, stamp, bits, uart, overflow;
    uint32_t can, other, group, esr, btr, gpio, tx, failed;
    uint32_t zero, drive, first, last, fired, ended, length, maxlag;
    int32_t peak_cmd, peak_rpm, peak_i, start_enc, end_enc, smallest, largest, travel;
    int32_t rc[4], peaks[4];
    Wheel w[4];
    Record data[RECORDS];
} Report;
_Static_assert(sizeof(Wheel) == 32 && sizeof(Record) == RECORD_BYTES &&
               offsetof(Report, length) == 120 && offsetof(Report, data) == 320,
               "format");

/* 同一套采样时刻与二进制格式供板端和主机回放使用。 */
static inline bool trial_record(const Bench *b, uint32_t ms, Record *r)
{
    if (!b->fired_once || b->stage >= LOCK) return false;
#ifdef YZ_TRIAL_CASCADE
    /* 每段最多 1.5 s 出力和 160 ms 滑行，六段全部放进原 SRAM 日志区。 */
    bool record = b->stage == RUN ||
                  ((b->stage == NEUTRAL || b->stage == ZERO) && ms - b->since < 160);
#else
    bool record = b->stage == RUN || ms - b->since < 240;
#endif
    if (!record || (ms - b->fired) % 16) return false;
    *r = (Record){.ms = ms, .stage = b->cycles * 100 + b->stage * 10 + b->direction};
    for (unsigned j = 0; j < 4; ++j) {
        r->set[j] = b->stage == RUN ? (int16_t)b->core.out.rotor_rpm[j] : 0;
        r->cmd[j] = b->amps[j];
        r->rpm[j] = b->w[j].rpm;
        r->current[j] = b->w[j].current;
#ifdef YZ_TRIAL_CASCADE
        const float e = b->stage == RUN ? b->core.wheel_axis[j].angle_error * 1e6f : 0;
        r->error_urad[j] = (int16_t)(e < -32767 ? -32767 : e > 32767 ? 32767 : e);
#endif
    }
    return true;
}
#endif
