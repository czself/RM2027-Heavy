/* R4 plant playback vs. R5 application. The separate M4 test runs the transport and kernel. */
#include "app/yz_report.h"
#include "board/drive/yz_io.h"
#include "board/drive/yz_settings.h"
#include "yz_plant.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { \
    fprintf(stderr, "%s:%d: cycle %u: %s\n", __FILE__, __LINE__, control.ticks, #x); \
    exit(1); } } while (0)

static YzControl control;
static YzFrame captured;
static unsigned submissions, powered;

bool yz_io_busy(void) { return false; }
void yz_io_cancel(void) {}
void yz_io_feedback(const YzFrame *f) { (void)f; }
YzReason yz_io_poll(bool send, const YzMotion *m, const YzFeedback *fb)
{
    (void)send; (void)m; (void)fb;
    return YZ_OK;
}
bool yz_io_queue(const YzPreview *p)
{
    CHECK(p->count == 1 && !p->serial_master_zero);
    captured = p->frame[0];
    CHECK(captured.bus == 1 && captured.id == 0x200 && captured.dlc == 8);
    ++submissions;
    if (memcmp(captured.data, (uint8_t[8]){0}, 8)) ++powered;
    return true;
}

static void advance(YzSim *s, unsigned ticks)
{
    for (unsigned i = 0; i < ticks; ++i) {
        const YzImuSample imu = {.stamp_ms = s->now + YZ_TICK_MS - 2,
            .accel_g = {0,0,1}, .gyro_radps = {0,0,s->plant.speed.YawRadps + s->gyro_bias_radps}};
        for (unsigned ms = 1; ms < YZ_TICK_MS; ++ms)
            CHECK(!yz_control_poll(&control, s->now + ms, 0, false));
        CHECK(yz_sim_tick(s) && s->motion.stage != YZ_FAULT);
        control.feedback = s->fb;
        CHECK(yz_control_poll(&control, s->now, 0, false));
        yz_control_step(&control, s->now, &s->radio, s->imu_dropout ? NULL : &imu);
        yz_control_commit(&control, s->now, 0, false);
        CHECK(control.motion.stage == s->motion.stage && control.motion.reason == s->motion.reason);
        CHECK(control.motion.imu.mode == s->motion.imu.mode);
        CHECK(submissions == s->ticks && s->frames.count == 1);
        CHECK(!memcmp(captured.data, s->frames.frame[0].data, 8));
        CHECK(yz_standalone_status.wheel_mask == 15 && yz_standalone_status.cascade);
    }
}

static void check_report(void)
{
    YzReport r = {0};
    char line[YZ_REPORT_BYTES];
    yz_scope_motor = 3;
    yz_report_snapshot(&r, &control);
    CHECK(r.axis_id == 3 && r.status.active && r.link);
    CHECK(yz_report_format(line, sizeof line, &r, true) && strstr(line, "YZ imu="));
    CHECK(yz_report_format(line, sizeof line, &r, false) && strstr(line, "axis=3 "));
    CHECK(!yz_report_format(line, 8, &r, true));
}

/* Faults arriving after the calculation must invalidate a nonzero pending command. */
static void check_precommit_faults(YzControl active, uint32_t now)
{
    const unsigned before = submissions;
    CHECK(active.motion.core.out.active && memcmp(captured.data, (uint8_t[8]){0}, 8));
    YzControl copy = active;
    yz_control_commit(&copy, now, 0, true);
    CHECK(submissions == before && !yz_last_preview.count && copy.tx_errors == 1);
    CHECK(copy.motion.reason == YZ_TRANSPORT && !copy.motion.core.out.active);
    copy = active;
    yz_control_commit(&copy, now, 1, false);
    CHECK(submissions == before + 1 && copy.motion.reason == YZ_RX_FAULT);
    CHECK(!memcmp(captured.data, (uint8_t[8]){0}, 8) && !copy.motion.core.out.active);
    puts("PASS bus-off and RX overrun between computation and transmission");
}

int main(void)
{
    YzSim s;
    YzConfig cfg;
    YzTuning tune;
    CHECK(yz_sim_init(&s, YZ_WHEELS, 0) && yz_drive_profile(&cfg, &tune));
    CHECK(yz_motion_init(&s.motion, &cfg, &tune));
    CHECK(yz_bind(&s.devices, &cfg, &s.bus[0], &s.bus[1]));
    CHECK(yz_control_init(&control, &s.bus[0], &s.bus[1]));
    s.imu_present = true;
    s.gyro_bias_radps = .012f;
    advance(&s, 345);
    CHECK(control.motion.imu.usable && control.motion.stage == YZ_READY);
    s.pilot.sa = true;
    advance(&s, 15);
    YzControl active = {0};
    for (int gear = YZ_DOWN; gear >= YZ_UP; --gear) {
        s.pilot.sc = (YzSwitch)gear;
        for (int sign = -1; sign <= 1; sign += 2) {
            s.yaw_disturbance_radps = .03f * sign;
            s.pilot.ch[2] = 430 * sign;
            advance(&s, 180);
            CHECK(control.motion.imu.mode == YZ_IMU_HOLD);
            if (!active.ticks) active = control;
            check_report();
            s.pilot.ch[2] = 0;
            s.pilot.ch[3] = -410 * sign;
            advance(&s, 190);
            s.imu_dropout = true;
            advance(&s, 8);
            CHECK(!control.motion.imu.usable && control.motion.stage == YZ_DRIVE);
            s.imu_dropout = false;
            s.pilot.ch[3] = 0;
            s.pilot.ch[0] = 350 * sign;
            advance(&s, 230);
            CHECK(control.motion.imu.mode == YZ_IMU_TURN);
            s.pilot.ch[0] = 0;
            s.yaw_disturbance_radps = 0;
            advance(&s, 200);
        }
    }
    s.pilot.sa = false;
    advance(&s, 30);
    CHECK(!yz_standalone_status.active && powered > 3000 && !control.tx_errors);
    printf("PASS %u matching R4/R5 frames (%u nonzero), 3 speeds, 6 directions, IMU gaps\n",
           submissions, powered);
    /* Restore the command of the selected driving cycle before injecting errors. */
    YzPreview preview;
    CHECK(yz_motion_frames(&preview, &active.devices, &active.motion));
    captured = preview.frame[0];
    check_precommit_faults(active, active.last_ms);

    /* The ISR's original timestamp survives queuing, even across wrap. */
    CHECK(yz_control_init(&control, &s.bus[0], &s.bus[1]));
    control.last_ms = UINT32_MAX - 2;
    YzRxFrame f = {.received_ms = UINT32_MAX, .frame = {.bus=1,.id=0x203,.dlc=8,.data={[6]=30}}};
    yz_control_receive(&control, &f);
    CHECK(control.feedback.wheel[2].stamp_ms == f.received_ms);
    CHECK(!yz_control_poll(&control, 0, 0, false) && yz_control_poll(&control, 1, 0, false));
    yz_control_step(&control, 1, &s.radio, NULL);
    unsigned before = submissions;
    yz_control_commit(&control, 5, 0, false);
    CHECK(submissions == before && control.tx_errors == 1 && !yz_last_preview.count);
    puts("PASS timestamp wrap and stale batch cancellation");
    return 0;
}
