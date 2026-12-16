/* Tests exercise the same CAN unpacking, controller, and byte-level actuator model
 * as the offline chassis. No test code is compiled into the target firmware. */
#include "yz_plant.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)
#define NEAR(x, y, tol) CHECK(fabsf((x) - (y)) <= (tol))

static void encoder_edges(void)
{
    YzEncoder e = {0};
    yz_count_rotor(&e, 8190, 0, 800);
    const uint32_t epoch = e.epoch;
    yz_count_rotor(&e, 3, 1, 800);
    CHECK(e.counts == 5 && e.epoch == epoch);
    yz_count_rotor(&e, 8191, 0, 800);
    CHECK(e.counts == 1 && e.epoch == epoch);
    yz_count_rotor(&e, 8189, 1, 800);
    CHECK(e.counts == UINT32_MAX && e.epoch == epoch);
    float delta;
    CHECK(yz_count_delta(1, UINT32_MAX, YZ_P19_REDUCTION, &delta));
    NEAR(delta, 2 * 6.2831853f / (8192 * YZ_P19_REDUCTION), 1e-9f);
    CHECK(yz_count_delta(UINT32_MAX, 1, 1, &delta));
    NEAR(delta, -2 * 6.2831853f / 8192, 1e-9f);
    CHECK(!yz_count_delta(40000, 1, 1, &delta));
    yz_count_rotor(&e, 4093, 1, 800); /* Exactly half a turn is ambiguous. */
    CHECK(e.epoch == epoch + 1 && !e.counts);
    yz_count_rotor(&e, 4094, 12, 800);
    CHECK(e.epoch == epoch + 2);
    yz_count_rotor(&e, 8192, 1, 800);
    CHECK(!e.valid);
    yz_count_rotor(&e, 0, 1, NAN);
    CHECK(!e.valid);
    CHECK(!yz_phase_valid((YzPhaseTune){8, .25f}, INFINITY));
    CHECK(yz_track_delta(-12.49f, 12.49f, 25, 30, 4, &delta));
    NEAR(delta, .02f, .00001f);
    CHECK(yz_track_delta(12.49f, -12.49f, 25, 30, 4, &delta));
    NEAR(delta, -.02f, .00001f);
    CHECK(!yz_track_delta(10, -10, 25, 30, 4, &delta));
    CHECK(!yz_track_delta(0, 0, 0, 30, 4, &delta));
    CHECK(!yz_track_delta(0, 0, 25, 30, 12, &delta));
}

static void phase_edges(void)
{
    YzAxis a = {0};
    const YzPhaseTune t = {8,.25f};
    CHECK(yz_follow_rotation(&a, t, 3, 1, 0, 0, UINT32_MAX - 2));
    CHECK(yz_follow_rotation(&a, t, 3, 1, .5f, .002f, 1));
    NEAR(a.angle_error, .002f, 1e-6f);
    NEAR(a.request, 1.016f, 1e-6f);
    CHECK(yz_follow_rotation(&a, t, 3, 1, .5f, .002f, 1));
    NEAR(a.angle_error, .002f, 1e-6f); /* Duplicate timestamp. */
    CHECK(yz_follow_rotation(&a, t, 3, -1, 1, .004f, 5));
    CHECK(!a.angle_error && a.request == -1);
    CHECK(yz_follow_rotation(&a, t, 3, 0, -1, -.004f, 9));
    CHECK(!a.angle_error && !a.request);
    for (unsigned n = 1; n < 65; ++n) {
        CHECK(yz_follow_rotation(&a, t, 3, 2.9f, 0, 0, 9 + 4 * n));
        CHECK(a.request <= 3 && a.angle_error <= .25f / 8);
    }
    CHECK(!yz_follow_rotation(&a, t, 3, 0, 0, 0, 500));
    a = (YzAxis){0};
    CHECK(yz_follow_rotation(&a, t, 3, 2, 2, 0, 100));
    CHECK(yz_follow_rotation(&a, t, 3, -2, 2, 0, 100));
    CHECK(a.reanchor);
    CHECK(yz_follow_rotation(&a, t, 3, -2, 2, .016f, 108));
    CHECK(!a.reanchor && !a.angle_error && a.request == -2 && !a.blocked_ms);
    /* 齿隙内 ±3 计数来回抖动，不能绕开堵转检测。 */
    a = (YzAxis){0};
    CHECK(yz_follow_rotation(&a, t, 3, .2f, 0, 0, 0));
    for (unsigned n = 1; n <= 75; ++n) {
        float d = (n % 2 ? 3 : -3) * (6.2831853f / (8192 * YZ_P19_REDUCTION));
        CHECK(yz_follow_rotation(&a, t, 3, .2f, 0, d, n * 4) == (n < 75));
    }
}

static void advance(YzSim *s, unsigned ms)
{
    for (unsigned i = 0; i < ms; i += YZ_TICK_MS) CHECK(yz_sim_tick(s));
}

static void arm(YzSim *s, YzSwitch mode)
{
    CHECK(yz_sim_cascade(s, YZ_ALL, 0));
    s->pilot.sb = mode;
    advance(s, 60);
    CHECK(s->motion.stage == YZ_READY);
    s->pilot.sa = true;
    advance(s, 60);
    CHECK(s->motion.stage == (mode == YZ_DOWN ? YZ_DRIVE : YZ_MANUAL));
}

static void locked(YzSim *s)
{
    CHECK(s->motion.stage == YZ_FAULT && !s->motion.core.out.active);
    for (unsigned j = 0; j < 4; ++j) {
        CHECK(!s->motion.core.wheel_axis[j].active && !s->motion.core.pi[j].PID.HasHistory);
        CHECK(s->plant.current[j] == 0 && !s->plant.enabled[j]);
    }
    for (unsigned j = 0; j < 2; ++j)
        CHECK(!s->motion.core.track_axis[j].active && !s->motion.core.leg_axis[j].active);
}

static void feedback_faults(void)
{
    for (unsigned id = 1; id <= 8; ++id) {
        YzSim s;
        arm(&s, YZ_DOWN);
        s.pilot.ch[2] = 360;
        advance(&s, 160);
        if (id < 5) s.mute_wheel = id;
        else s.mute_dm = id;
        advance(&s, 16);
        locked(&s);
        CHECK(s.motion.core.state == YZ_ANGLE_FAULT && s.motion.core.angle_fault_id == id);
        s.mute_wheel = s.mute_dm = 0;
        advance(&s, 60);
        locked(&s);
        s.pilot.sa = false;
        s.pilot.ch[2] = 0;
        advance(&s, 120);
        CHECK(s.motion.stage == YZ_READY && !s.motion.core.angle_fault_id);
        s.pilot.sa = true;
        advance(&s, 60);
        CHECK(s.motion.stage == YZ_DRIVE);
        for (unsigned i = 0; i < 4; ++i) CHECK(!s.motion.core.wheel_axis[i].angle_error);
    }

    for (unsigned id = 1; id <= 4; ++id) {
        YzSim s;
        arm(&s, YZ_DOWN);
        s.pilot.ch[2] = 580;
        s.stuck_wheel = id;
        advance(&s, 600);
        locked(&s);
        CHECK(s.motion.core.angle_fault_id == id);
    }
    for (unsigned id = 1; id <= 8; ++id) {
        YzSim s;
        arm(&s, YZ_DOWN);
        if (id <= 4) s.plant.rotor_counts[id - 1] += 4000;
        else if (id <= 6) s.plant.track_angle[id - 5] += .5f;
        else s.plant.q[id - 7] -= .01f;
        advance(&s, 4);
        if (id >= 7) {
            /* Within the permissible reference lead, restore the leg on the correct side. */
            CHECK(s.motion.stage == YZ_DRIVE);
            CHECK(s.motion.core.leg_axis[id - 7].request * (id == 7 ? 1 : -1) > 0);
            advance(&s, 180);
            NEAR(s.plant.q[id - 7], s.motion.tune.home_rad, .001f);
            s.plant.q[id - 7] -= .03f;
            advance(&s, 4);
            locked(&s);
            CHECK(s.motion.core.state == YZ_LEG_LIMIT);
        } else {
            locked(&s);
            CHECK(s.motion.core.angle_fault_id == id);
        }
    }
}

static void pause_and_wrap(void)
{
    YzSim s;
    arm(&s, YZ_MIDDLE);
    s.pilot.sd = true;
    s.pilot.ch[2] = 660;
    unsigned wraps[2] = {0};
    for (unsigned n = 0; n < 1850; ++n) {
        float old[2] = {s.fb.track[0].position_rad, s.fb.track[1].position_rad};
        advance(&s, 4);
        CHECK(s.motion.stage == YZ_MANUAL);
        for (unsigned i = 0; i < 2; ++i) {
            if (fabsf(s.fb.track[i].position_rad - old[i]) > 20) ++wraps[i];
            CHECK(fabsf(s.motion.core.track_axis[i].angle_error) <= 1.4f / 22);
        }
    }
    CHECK(wraps[0] >= 2 && wraps[1] >= 2);
    s.pilot.ch[1] = 490;
    advance(&s, 300);
    CHECK(fabsf(s.plant.qdot[0]) > .1f && fabsf(s.plant.qdot[1]) > .1f);
    s.pilot.sd = false;
    for (unsigned k = 0; k < 3 && !s.motion.paused; ++k) advance(&s, 4);
    CHECK(s.motion.paused && s.motion.stage == YZ_MANUAL);
    for (unsigned i = 0; i < 4; ++i) CHECK(!s.plant.current[i]);
    for (unsigned i = 0; i < 2; ++i) {
        CHECK(!s.motion.core.track_axis[i].request && !s.motion.core.track_axis[i].angle_error);
        CHECK(!s.motion.core.leg_axis[i].request && !s.motion.core.out.leg_wire_radps[i]);
        NEAR(s.motion.core.out.leg_rad[i], s.fb.leg[i].position_rad, 1e-6f);
    }
    s.pilot.sa = false;
    advance(&s, 24);
    CHECK(!s.motion.core.out.active);
}

/* Decode with double precision, independently of the MIT encoder and plant.
 * Even the nominal zero-speed and zero-feedforward words have a half-bin bias. */
static void leg_endpoints(void)
{
    YzSim s;
    CHECK(yz_sim_cascade(&s, YZ_ALL, 0));
    YzConfig cfg = s.motion.core.cfg;
    cfg.groups = YZ_LEGS;
    cfg.leg[0].zero_rad = .1703f;
    cfg.leg[1].zero_rad = -.1703f;
    CHECK(yz_bind(&s.devices, &cfg, &s.bus[0], &s.bus[1]));
    for (unsigned end = 0; end < 2; ++end) {
        for (unsigned n = 0; n <= 50; ++n) {
            YzChassis c;
            CHECK(yz_init(&c, &cfg) == YZ_NEED_STOP);
            CHECK(yz_step(&c, 0, &(YzCommand){0}, NULL) == YZ_IDLE);
            YzFeedback fb = {0};
            YzCommand cmd = {.stamp_ms = 4, .groups = YZ_LEGS};
            for (unsigned i = 0; i < YZ_SIDES; ++i) {
                const YzLeg *l = cfg.leg + i;
                cmd.crank_rad[i] = end ? l->max_rad : l->min_rad;
                float q = cmd.crank_rad[i] + (end ? -1 : 1) * (.00005f + n * .00038f);
                fb.leg[i] = (YzSample){.valid = true, .stamp_ms = 4,
                    .position_rad = l->zero_rad + l->dm.motor.sign * q};
            }
            CHECK(yz_step(&c, 4, &cmd, &fb) == YZ_RUNNING);
            YzPreview plan;
            CHECK(yz_preview(&plan, &s.devices, &c) && plan.count == 2);
            for (unsigned i = 0; i < YZ_SIDES; ++i) {
                const YzLeg *l = cfg.leg + i;
                const uint8_t *b = plan.frame[i].data;
                CHECK(plan.frame[i].id == l->dm.motor.id);
                double p = 25.0 * (256 * b[0] + b[1]) / 65535 - 12.5;
                double v = 20.0 * (16 * b[2] + (b[3] >> 4)) / 4095 - 10;
                double kp = 500.0 * (256 * (b[3] & 15) + b[4]) / 4095;
                double kd = 5.0 * (16 * b[5] + (b[6] >> 4)) / 4095;
                double ff = 56.0 * (256 * (b[6] & 15) + b[7]) / 4095 - 28;
                CHECK(kp > 0 && kd > 0 && fabs(v) <= cfg.leg_rate_radps);
                double pos = l->dm.motor.sign * (p - l->zero_rad);
                double eq = pos + l->dm.motor.sign * (kd * v + ff) / kp;
                CHECK(pos >= l->min_rad && pos <= l->max_rad);
                CHECK(eq >= l->min_rad && eq <= l->max_rad);
            }
        }
    }
}

static void settings(void)
{
    YzSim s;
    CHECK(yz_sim_cascade(&s, YZ_ALL, 0));
    const YzConfig good = s.motion.core.cfg;
    YzConfig cfg;
    YzChassis c;
#define BAD(k,v) do {cfg=good; cfg.k=(v); CHECK(yz_init(&c,&cfg)==YZ_INVALID_CONFIG);} while(0)
    BAD(loops.wheel[0].kp, NAN);
    BAD(loops.wheel[1].trim_radps, -1);
    BAD(loops.wheel[2].kp, 300);
    BAD(loops.track[0].kp, 0);
    BAD(loops.track_wrap_rad[1], 0);
    BAD(loops.leg_kp[0], 0);
    BAD(loops.leg_kp[1], 200);
#undef BAD
}

int main(void)
{
    encoder_edges();
    phase_edges();
    settings();
    leg_endpoints();
    feedback_faults();
    pause_and_wrap();
    puts("PASS: multi-turn counts, 8 link losses, 4 blocked wheels, jump rejection, pause, rearm");
}
