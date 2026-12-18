#ifndef YZ_TRACK_KEYS_H
#define YZ_TRACK_KEYS_H
#include "yz_radio.h"
#include "yz_still.h"

/* Only the two CAN1 MIT drives, IDs 5 and 6, are addressed by this module.
 * exchange must return one fresh reply after confirmed TXOK. A possibly
 * transmitted or timed-out request must never be repeated. Only an exact
 * RQCP|ALST result without TXOK may be resubmitted within the original deadline. */
enum {
    YTK_POLL=1, YTK_GET, YTK_SET, YTK_ENABLE, YTK_MOVE, YTK_ZERO, YTK_DISABLE,
    YTK_PREPARE, YTK_CRUISE
};
typedef struct {
    uint8_t id, op;
    uint32_t lo, hi, deadline_us;
} YzTrackKeyRequest;
typedef struct { uint32_t tx_us, rx_us, lo, hi; } YzTrackKeyReply;
typedef struct {
    void *user;
    uint32_t (*now_us)(void *);
    bool (*service)(void *);
    bool (*exchange)(void *, const YzTrackKeyRequest *, YzTrackKeyReply *);
} YzTrackKeyIo;

typedef enum {
    YTK_WAIT=1, YTK_PREFLIGHT=2, YTK_READY=3, YTK_RUNNING=4,
    YTK_FAULT=16, YTK_CLOSING=24, YTK_STOPPED=25,
    YTK_CONFIGURE=26, YTK_ENABLING=27, YTK_STOP_CHECK=28, YTK_RESTORE=29
} YzTrackKeyStage;
typedef enum {
    YTK_OK, YTK_INPUT, YTK_PREFLIGHT_FAULT, YTK_EXCHANGE, YTK_STATUS,
    YTK_SPEED, YTK_TORQUE, YTK_TEMPERATURE, YTK_POSITION, YTK_TIMING,
    YTK_STOP_FAILED, YTK_WATCHDOG, YTK_NEUTRAL_FAILED, YTK_STALLED, YTK_SKEW
} YzTrackKeyReason;
enum {
    YTK_PERIOD_US=3000, YTK_REPLY_US=1800, YTK_FEEDBACK_US=4000, YTK_SERVICE_GAP_US=6000,
    YTK_KP_RAW=327, YTK_CRUISE_KP_RAW=450, YTK_KD_RAW=491,
    YTK_PREFLIGHT_SAMPLES=32, YTK_STOP_SAMPLES=16
};

typedef struct {
    YzTrackKeyIo io;
    YzTrackKeyStage stage;
    YzTrackKeyReason reason;
    uint8_t cruise_trim[2]; /* position codes, one history per shaft */
    uint32_t last_cycle_us, stop_us, breaks, lost, stick_events;
    uint32_t rx_us[2], last_change_us[2];
    uint16_t position[2], speed[2], torque[2];
    /* Mutually exclusive windows. Preserve the 252-byte F407 capture layout. */
    union {
        struct { uint16_t low[2], high[2]; } range;
        struct {
            uint16_t start[2];
            int16_t direction;
            bool demanded[2]; /* cleared only on entry to RUNNING */
        } straight;
    };
    uint16_t origin[2];
    float target[2];
    uint32_t moves[2];
    uint8_t changed, attempted, neutral, disabled, still, restored;
    uint8_t samples, index;
    bool initialized, off_seen, got_origin, cycle_valid, input_seen;
    bool faulted, retained_target, normal_release;
    YzStill stationary;
    YzTrackKeyReason cleanup_reason;
    uint8_t stalled_id; /* 5 or 6, latched before neutralization */
} YzTrackKeys;

bool yz_track_keys_init(YzTrackKeys *, const YzTrackKeyIo *);
/* Call at least once per millisecond. Returns without waiting for the next
 * period. At most four bounded exchanges occur during one due cycle.
 * An enabled, neutral frame must follow an observed neutral off frame.
 * Space release completes neutral/FD/stop/RID9 cleanup before another run. */
void yz_track_keys_tick(YzTrackKeys *, const YzRadio *, uint32_t now_ms);
bool yz_track_keys_frame(const YzTrackKeyRequest *, unsigned *can_id, unsigned *dlc);
/* Bits 0..7 stage, 8..15 reason. Header fields above retain cleanup evidence. */
uint32_t yz_track_keys_status(const YzTrackKeys *);
#endif
