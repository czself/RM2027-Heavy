#ifndef YZ_TRACK_PAIR_H
#define YZ_TRACK_PAIR_H
#include <stdint.h>
#include <stdbool.h>

/* Independent 2834 bench capture. One-way travel in encoder codes.
 * 5 runs negative, 6 positive. No wheel, leg or persistent save opcode. */
enum { TP_POLL=1, TP_GET, TP_SET, TP_ENABLE, TP_MOVE, TP_ZERO, TP_DISABLE };
enum { TP_PREFLIGHT=1, TP_BUS, TP_STATUS, TP_BOUND, TP_SKEW, TP_TIMEOUT,
       TP_GOAL, TP_PASSIVE, TP_NO_PROGRESS };
enum { TP_TARGET=96, TP_PERIOD=3000, TP_DURATION=360000, TP_CAP=768 };
typedef struct {
    uint32_t id, op, submit, tx, rx, lo, hi, a, b, valid;
} TrackEvent;
typedef struct {
    uint32_t magic, count, reason, origin[2], changed, attempted, neutral, disabled,
             still, restored, started, stopped, peak_skew, goal_count, cycles;
    TrackEvent events[TP_CAP];
} TrackLog;
_Static_assert(sizeof(TrackLog)==30784,"track pair capture ABI");

typedef struct {
    unsigned id, op, lo, hi, deadline;
} TrackRequest;
typedef struct {
    uint32_t (*now)(void);
    bool (*service)(void);
    bool (*send)(const TrackRequest *,volatile TrackEvent *);
    volatile TrackLog *log;
} TrackIO;
bool tp_run(TrackIO *io, const unsigned origin[2], bool powered);
bool tp_frame(const TrackRequest *req, unsigned *addr, unsigned *dlc);
bool tp_advance(unsigned goal[2], const int travel[2]);
#endif
