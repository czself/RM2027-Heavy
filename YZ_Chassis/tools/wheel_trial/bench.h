#ifndef YZ_WHEEL_TRIAL_BENCH_H
#define YZ_WHEEL_TRIAL_BENCH_H
#include "yz_radio.h"
#include "yz_chassis.h"

enum { PASSIVE = 0, WAIT_LOW, WAIT_SA, NEUTRAL, TRIGGER, RUN, ZERO, LOCK };
enum Reason {
    OK = 0,
    NORMAL,
    RELEASE,
    LINK,
    SWITCH,
    NO_RC,
    FEEDBACK,
    OVER_SPEED,
    WRONG_WAY,
    OTHER_WHEEL,
    HOT,
    CURRENT,
    NO_RESPONSE,
    BUS,
    LATE,
    TIMEOUT,
    LIMIT,
    ANGLE,
    HARDWARE
};
enum { CAP = 980, RUN_MS = 1500, PERIOD = 4 };
typedef struct {
    uint32_t n, stamp, angle, gap, travel;
    int rpm, current, temp;
} Wheel;
typedef struct {
    YzRadio radio;
    Wheel w[4];
    YzEncoder encoder[4];
    YzChassis core;
    int16_t amps[4];
    int direction, intents;
    unsigned neutral_ms, cycles;
    uint32_t base[4];
    uint32_t stage, reason, request, since, fired, ended, rpm_seen, ready_ms, push_ms;
    uint32_t last_break, last_loss, start_angle, ramp, last_update, faults;
    int cmd;
    bool fired_once, eligible;
} Bench;
bool bench_init(Bench *b);
void bench_sample(Bench *b, unsigned i, uint32_t ms, unsigned angle, int rpm);
void bench_step(Bench *b, uint32_t now, bool request);
void finish(Bench *b, uint32_t now, enum Reason why);
uint32_t pair(int x, int y);
#endif
