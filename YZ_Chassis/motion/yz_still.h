#ifndef YZ_STILL_H
#define YZ_STILL_H
#include <stdint.h>
#include <stdbool.h>

/* ID 5 disabled-state estimator only. Source, status, torque, temperature and
 * timestamps must already have passed the caller's independent checks.
 * Discard pre-enable history after any enable. A stop assessment must use a
 * new window collected after verified FD; this does not prove load support. */
enum { YZ_STILL_SAMPLES=32, YZ_STILL_SPEED_MIN=2031, YZ_STILL_SPEED_MAX=2064 };
typedef struct {
    uint16_t position[YZ_STILL_SAMPLES],speed[YZ_STILL_SAMPLES];
    uint16_t anchor,anchor_low,anchor_high;
    uint8_t count,next;
    bool rejected;
} YzStill;

void yz_still_init(YzStill *);
/* Returns false for malformed values, a speed outside the bounded estimator
 * range, or a position more than two codes from the first sample. Rejection is
 * latched, including when the offending row later leaves the rolling window.
 * Returns true while filling the window, which alone does not mean stationary. */
bool yz_still_push(YzStill *,unsigned position,unsigned speed);
/* Requires 32 new samples, span <= 2, endpoint displacement <= 1, half-window
 * position means within 0.25 code, median speed in [2047,2048], and population
 * speed standard deviation <= 5 raw codes. Uses integer arithmetic only. */
bool yz_still_ready(const YzStill *);
#endif
