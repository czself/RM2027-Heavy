/* Chassis-only regression. Change only operator inputs and simulated motion. */
#include "yz_plant.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks, failures;
static bool cascade;
#define REQUIRE(test) do { if (!(test)) { \
    fprintf(stderr, "fixture failed on line %d: %s\n", __LINE__, #test); exit(2); } } while (0)

static void expect(const YzSim *s, bool ok, const char *what)
{
    ++checks;
    if (ok) return;
    ++failures;
    fprintf(stderr, "%s at %u ms: stage=%s reason=%d travel=%.4f x=%.4f\n",
            what, s->now, yz_stage_name(s->motion.stage), s->motion.reason,
            s->motion.distance_m, s->plant.x);
}

static void run(YzSim *s, unsigned ms)
{
    for (unsigned i = 0; i < ms && s->motion.stage != YZ_FAULT; i += YZ_TICK_MS)
        REQUIRE(yz_sim_tick(s));
}

static void at(YzSim *s, YzStage stage)
{
    for (unsigned i = 0; i < 6000 && s->motion.stage != stage &&
         s->motion.stage != YZ_FAULT; i += YZ_TICK_MS) run(s, YZ_TICK_MS);
    REQUIRE(s->motion.stage == stage);
}

static void begin(YzSim *s, YzSwitch height)
{
    s->pilot.sb = YZ_UP;
    s->pilot.sc = height;
    run(s, 120);
    s->pilot.sa = true;
    run(s, 180);
    REQUIRE(s->motion.stage == YZ_WAIT);
    s->pilot.sd = true;
    at(s, YZ_SEEK);
}

static void start(YzSim *s, YzSwitch height)
{
    REQUIRE((cascade ? yz_sim_cascade : yz_sim_init)(s, YZ_ALL, yz_step_height(height)));
    begin(s, height);
}

static void fork_trial(YzSim *s, const YzSim *initial)
{
    *s = *initial;
    REQUIRE(yz_bind(&s->devices, &s->motion.core.cfg, &s->bus[0], &s->bus[1]));
}

static void before_confirm(YzSim *s, bool second)
{
    start(s, YZ_UP);
    at(s, YZ_LIFT);
    at(s, YZ_CONFIRM);
    REQUIRE(yz_sim_support(&s->plant));
    s->pilot.sd = false;
    run(s, 120);
    if (second) {
        s->pilot.sd = true;
        at(s, YZ_VERIFY);
        REQUIRE(s->plant.crossed);
        s->pilot.sd = false;
        run(s, 120);
    }
    for (unsigned k = 0; k < 2 && s->ticks % 3; ++k) run(s, YZ_TICK_MS);
    REQUIRE(s->ticks % 3 == 0);
    REQUIRE(s->motion.confirmed_down);
}

static void roll(YzSim *s, float speed, bool opposed)
{
    const float rpm = speed * YZ_P19_REDUCTION * YZ_RADPS_TO_RPM / YZ_WHEEL_RADIUS_M;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        float sign = (i == 0 || i == 3) ? -1 : 1;
        if (opposed && i >= 2) sign = -sign;
        s->plant.rpm[i] = sign * rpm;
    }
    run(s, YZ_TICK_MS);
}

static void packet(YzSim *s)
{
    uint8_t buf[ET08_FRAME_BYTES];
    yz_sbus(&s->pilot, buf);
    REQUIRE(yz_radio_feed(&s->radio, buf, sizeof buf, s->now + YZ_TICK_MS));
}

static void between_sd_positions(YzSim *s)
{
    uint8_t buf[ET08_FRAME_BYTES];
    yz_sbus(&s->pilot, buf);
    REQUIRE(s->pilot.sc == YZ_UP);
    for (unsigned j = 0; j < 11; ++j) {
        const unsigned bit = 55 + j;
        const unsigned mask = 1u << (bit % 8);
        if (1224u & (1u << j)) buf[1 + bit / 8] |= mask;
        else buf[1 + bit / 8] &= ~mask;
    }
    REQUIRE(!yz_radio_feed(&s->radio, buf, sizeof buf, s->now + YZ_TICK_MS));
    REQUIRE(s->radio.sd_transition && !s->radio.proceed);
}

static void stop_edges(void)
{
    for (unsigned second = 0; second < 2; ++second) {
        YzSim initial;
        before_confirm(&initial, second != 0);
        const YzStage waiting = second ? YZ_VERIFY : YZ_CONFIRM;
        for (unsigned k = 0; k < 5; ++k) {
            YzSim s;
            fork_trial(&s, &initial);
            s.pilot.sd = true;
            if (k < 2) roll(&s, .10f, k != 0);
            else if (k == 2 || k == 4) {
                s.mute_radio = true;
                s.pilot.ch[0] = 660;
                if (k == 2) packet(&s);
                else between_sd_positions(&s);
                s.pilot.ch[0] = 0;
                packet(&s);
                run(&s, YZ_TICK_MS);
                s.mute_radio = false;
            } else {
                s.mute_wheel = 2;
                run(&s, YZ_TICK_MS);
                s.mute_wheel = 0;
            }
            const char *why[] = {"moving at SD edge", "wheel speeds cancelling",
                                 "stick movement masked by next frame", "stale wheel at SD edge",
                                 "stick movement during SD transition"};
            expect(&s, s.motion.stage == waiting && !s.motion.confirmed_down, why[k]);
            /* One moving sample only. Long coast has a separate travel test. */
            if (k < 2) roll(&s, 0, false);
            run(&s, 180);
            expect(&s, s.motion.stage == waiting, "rejected edge reused while SD held up");
        }
        initial.mute_radio = true;
        between_sd_positions(&initial);
        run(&initial, YZ_TICK_MS);
        initial.pilot.sd = true;
        packet(&initial);
        run(&initial, YZ_TICK_MS);
        expect(&initial, initial.motion.stage == (second ? YZ_DONE : YZ_RETRACT),
               "valid confirmation across switch transition was blocked");
    }
}

static void paused_travel(void)
{
    const YzStage stages[] = {YZ_SEEK, YZ_LIFT, YZ_CROSS, YZ_EXIT, YZ_LEVEL};
    for (unsigned i = 0; i < sizeof stages / sizeof *stages; ++i) {
        YzSim s;
        if (stages[i] >= YZ_EXIT) {
            before_confirm(&s, false);
            s.pilot.sd = true;
        } else start(&s, YZ_UP);
        at(&s, stages[i]);
        if (stages[i] != YZ_LEVEL) run(&s, 400);
        s.pilot.sd = false;
        run(&s, 120);
        REQUIRE(s.motion.paused && s.motion.stage == stages[i]);
        for (unsigned j = 0; j < 1250 && s.motion.stage != YZ_FAULT; ++j)
            roll(&s, .10f, false);
        expect(&s, s.motion.stage == YZ_FAULT && s.motion.reason == YZ_TRAVEL &&
                   !s.motion.core.out.active, "continued travel during pause");
    }
    YzSim s;
    start(&s, YZ_UP);
    run(&s, 600);
    s.pilot.sd = false;
    run(&s, 800);
    s.high_load = s.no_contact = s.pilot.sd = true;
    run(&s, 400);
    expect(&s, !s.plant.touching && s.motion.reason == YZ_CONTACT,
           "loaded resume without a new free run");

    start(&s, YZ_UP);
    run(&s, 600);
    s.mute_radio = true;
    s.pilot.sd = false;
    packet(&s);
    s.pilot.sd = true;
    packet(&s);
    run(&s, YZ_TICK_MS);
    expect(&s, s.motion.paused && !s.motion.free_running && !s.motion.body.ForwardMps,
           "pause masked by next frame");
    s.mute_radio = false;
    run(&s, 250);
    expect(&s, s.motion.paused && !s.motion.body.ForwardMps, "hidden pause auto-resumed");
    s.pilot.sd = false;
    run(&s, 120);
    s.pilot.sd = true;
    run(&s, 480);
    expect(&s, s.motion.stage == YZ_SEEK && !s.motion.paused && s.motion.free_running,
           "fresh pause and resume did not re-qualify");

    /* A slow rollback is dangerous even when total forward travel is still positive. */
    for (unsigned offset = 0; offset <= 80; offset += 80) {
        start(&s, YZ_UP);
        run(&s, 700 + offset);
        const uint32_t begin_ms = s.now;
        for (unsigned j = 0; j < 80 && s.motion.stage != YZ_FAULT; ++j)
            roll(&s, -.05f, false);
        /* In the first phase the 300 ms net wheel travel check trips at 200 ms,
         * one tick before the 10 mm body rollback. Test both guards independently. */
        const bool wheel_first = cascade && !offset;
        const bool trigger = wheel_first ?
            s.motion.reason == YZ_CONTROL && s.motion.core.state == YZ_ANGLE_FAULT &&
                s.motion.core.angle_fault_id == 1 :
            s.motion.reason == YZ_TRAVEL;
        expect(&s, trigger && s.motion.stage == YZ_FAULT && !s.motion.core.out.active &&
                   s.now - begin_ms <= 204, "rollback within positive stage odometry");
    }

    before_confirm(&s, false);
    for (unsigned j = 0; j < 2000; ++j) roll(&s, j % 2 ? .002f : -.002f, false);
    expect(&s, s.motion.stage == YZ_CONFIRM && s.motion.confirmed_down,
           "zero-mean encoder jitter integrated into drift");
}

static void lost_contact(void)
{
    for (unsigned h = 0; h < 3; ++h) {
        YzSim initial;
        start(&initial, (YzSwitch)h);
        at(&initial, YZ_LIFT);
        for (unsigned i = 0; i < 2; ++i) {
            YzSim s;
            fork_trial(&s, &initial);
            s.loose_track = true;
            s.no_contact = (i == 0);
            s.one_contact = (i == 1);
            run(&s, 3000);
            expect(&s, s.motion.stage == YZ_FAULT && s.motion.reason == YZ_CONTACT &&
                       s.plant.x < 0, i ? "lost one contact in lift" : "early unload in lift");
        }
        YzSim late;
        fork_trial(&late, &initial);
        while (late.motion.stage == YZ_LIFT && late.motion.distance_m < .047f)
            run(&late, YZ_TICK_MS);
        REQUIRE(late.motion.stage == YZ_LIFT && late.plant.touching);
        late.no_contact = late.loose_track = true;
        run(&late, 3000);
        expect(&late, late.motion.reason == YZ_CONTACT, "coasting counted as loaded travel");
    }
}

static void motion_after_stop(void)
{
    for (unsigned retract = 0; retract < 2; ++retract) {
        YzSim s;
        if (retract) {
            before_confirm(&s, false);
            s.pilot.sd = true;
            at(&s, YZ_RETRACT);
        } else {
            start(&s, YZ_UP);
            at(&s, YZ_LIFT);
            at(&s, YZ_SETTLE);
            for (unsigned i = 0; i < 100 && !s.motion.settled; ++i) run(&s, YZ_TICK_MS);
            REQUIRE(s.motion.settled);
        }
        const float hold = s.plant.q[0];
        for (unsigned i = 0; i < 16; ++i) roll(&s, .05f, false);
        expect(&s, s.motion.stage == (retract ? YZ_RETRACT : YZ_SETTLE) &&
                   fabsf(s.plant.q[0] - hold) < .002f,
               retract ? "retracting after wheels restarted" : "lowering while rolling");
        roll(&s, 0, false);
        run(&s, 200);
        expect(&s, s.plant.q[0] > hold + .02f, "failed to resume after a verified stop");
    }
}

static void loads_and_slip(void)
{
    static const struct {
        float kd, load;
        YzReason reason;
    } cases[] = {{1.5f, 2.5f, YZ_TRACK_LAG}, {2, 3.25f, YZ_TRACK_LAG},
                 {2, 1.25f, YZ_TRAVEL}, {2, 2.5f, YZ_OK}};
    for (unsigned h = 0; h < 3; ++h) {
        for (unsigned k = 0; k < sizeof cases / sizeof *cases; ++k) {
            YzSim s;
            const YzSwitch sc = (YzSwitch)h;
            REQUIRE((cascade ? yz_sim_cascade : yz_sim_init)(&s, YZ_ALL, yz_step_height(sc)));
            YzConfig cfg = s.motion.core.cfg;
            cfg.dm.track_kd = cases[k].kd;
            REQUIRE(yz_motion_init(&s.motion, &cfg, &s.motion.tune));
            s.resistance_nm = cases[k].load;
            begin(&s, sc);
            if (cases[k].reason != YZ_OK) {
                run(&s, 5600);
                expect(&s, s.motion.reason == cases[k].reason && !s.motion.core.out.active,
                       "resistance outside usable range did not trip guard");
                continue;
            }
            at(&s, YZ_LIFT);
            run(&s, 128);
            for (unsigned i = 0; i < 2; ++i) {
                const YzSample *track = &s.fb.track[i];
                float error = fabsf(track->speed - s.motion.core.out.track_radps[i]);
                expect(&s, fabsf(fabsf(track->torque_nm) - cases[k].load) < .02f &&
                           fabsf(error * cases[k].kd - cases[k].load) < .05f,
                       "reported track load inconsistent with speed error");
            }
            at(&s, YZ_CROSS);
            s.wheel_grip = .95f;
            at(&s, YZ_CONFIRM);
            run(&s, 800);
            expect(&s, !yz_sim_support(&s.plant) && s.motion.stage == YZ_CONFIRM,
                   "wheel odometry alone confirmed guide support");
        }
    }
}

int main(int argc, char **argv)
{
    cascade = argc == 2 && !strcmp(argv[1], "--cascade");
    if (argc > 1 && !cascade) return 2;
    stop_edges();
    paused_travel();
    lost_contact();
    motion_after_stop();
    loads_and_slip();
    printf("Step disturbances: %u checks, %u failures\n", checks, failures);
    return failures != 0;
}
