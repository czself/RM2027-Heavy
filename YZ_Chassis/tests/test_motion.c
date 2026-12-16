#include "yz_plant.h"
#include "board/yz_profile.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;
#define CHECK(expr) do { ++checks; if (!(expr)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expr); exit(1); } } while (0)
#define NEAR(a,b,e) CHECK(fabsf((a)-(b)) < (e))

static void advance(YzSim *s, unsigned ms)
{
    for (unsigned i = 0; i < ms; i += YZ_TICK_MS) {
        CHECK(yz_sim_tick(s));
        CHECK(s->plant.peak_current <= s->motion.core.cfg.wheel_pi.CurrentLimit);
    }
}

static void until(YzSim *s, YzStage wanted, unsigned ms)
{
    for (unsigned i = 0; i < ms && s->motion.stage != wanted; i += YZ_TICK_MS)
        advance(s, YZ_TICK_MS);
    if (s->motion.stage != wanted)
        fprintf(stderr, "at %u ms: %s, expected %s, reason %d, core %d\n", s->now,
                yz_stage_name(s->motion.stage), yz_stage_name(wanted),
                s->motion.reason, s->motion.core.state);
    CHECK(s->motion.stage == wanted);
}

static void arm(YzSim *s, uint8_t groups, YzSwitch sb, float h)
{
    CHECK(yz_sim_init(s, groups, h));
    s->pilot.sb = sb;
    s->pilot.sc = YZ_UP;
    advance(s, 24);
    CHECK(s->motion.stage == YZ_READY);
    s->pilot.sa = true;
    advance(s, 24);
    CHECK(s->motion.stage == (sb == YZ_DOWN ? YZ_DRIVE : sb == YZ_MIDDLE ? YZ_MANUAL : YZ_WAIT));
}

static void off(const YzSim *s)
{
    CHECK(!s->motion.core.out.active);
    CHECK(!s->frames.serial_master_zero);
    CHECK(s->frames.count == (s->motion.core.cfg.groups == YZ_ALL ? 5 : 1));
    for (unsigned i = 0; i < 4; ++i)
        CHECK(!s->plant.current[i] && !s->plant.enabled[i]);
    for (unsigned j = 1; j < s->frames.count; ++j) {
        const uint8_t *d = s->frames.frame[j].data;
        CHECK(!memcmp(d, "\xff\xff\xff\xff\xff\xff\xff\xfd", 8));
    }
}

static void radio(void)
{
    uint8_t packet[25];
    YzRadio r = {0};
    for (unsigned a = 0; a < 6; ++a) for (unsigned b = 0; b < 6; ++b) {
        YzPilot p = {.ch = {380, 100, 660, 101}, .sa = a < 3, .sb = a % 3,
                     .sd = b < 3, .sc = b % 3};
        yz_sbus(&p, packet);
        CHECK(yz_radio_feed(&r, packet, sizeof packet, 10 + a * 6 + b));
        CHECK(r.enabled == p.sa && r.proceed == p.sd && r.mode == p.sb && r.height == p.sc);
        NEAR(r.forward, 1, 1e-6f);
        NEAR(r.left, 1.0f / 560, 1e-6f);
        NEAR(r.yaw, 0.5f, 1e-6f);
        CHECK(!r.extend);
    }
    uint32_t stamp = r.stamp_ms;
    CHECK(!yz_radio_feed(&r, packet, 24, 50));
    packet[0] = 0x55;
    CHECK(!yz_radio_feed(&r, packet, 25, 51) && r.bad == 2);
    packet[0] = 15;
    CHECK(!r.valid && !r.enabled && r.stamp_ms == stamp);
    CHECK(yz_radio_feed(&r, packet, 25, 51));
    stamp = r.stamp_ms;
    packet[23] = 4;
    CHECK(!yz_radio_feed(&r, packet, 25, 52) && r.lost == 1 && r.valid);
    CHECK(r.stamp_ms == stamp);
    packet[23] = 12;
    CHECK(!yz_radio_feed(&r, packet, 25, 53) && !r.valid && !r.enabled);
    yz_sbus(&(YzPilot){.sa = true, .sc = (YzSwitch)3}, packet);
    CHECK(!yz_radio_feed(&r, packet, 25, 54) && !r.valid);
    yz_sbus(&(YzPilot){.sa = true, .sb = (YzSwitch)3}, packet);
    CHECK(!yz_radio_feed(&r, packet, 25, 55) && !r.valid);
    yz_sbus(&(YzPilot){.sa = false, .ch = {-900, 700, -970, -930}}, packet);
    CHECK(yz_radio_feed(&r, packet, 25, 56) && r.valid);
    CHECK(r.yaw == -1 && r.forward == -1 && r.left == -1 && r.extend == 1);
}

static void geometry(void)
{
    float q, prev = 0, pitch;
    CHECK(yz_guide_pitch(YZ_WHEEL_RADIUS_M, &pitch));
    NEAR(pitch * 57.29578f, 2.060662f, 0.0001f);
    for (unsigned i = 0; i <= 200; ++i) {
        YzPoint d;
        CHECK(yz_crank_for_height(i / 1000.0f, 0, &q));
        CHECK(q < prev);
        CHECK(yz_axle_delta(q, 0, &d));
        NEAR(d.z, i / 1000.0f, 0.000002f);
        prev = q;
    }
    NEAR(q * 57.29578f, -103.684314f, 0.0001f);
    CHECK(yz_crank_for_height(0.2f, pitch, &q));
    NEAR(q * 57.29578f, -96.79159f, 0.00015f);
    CHECK(!yz_crank_for_height(0.201f, 0, &q));
    CHECK(!yz_crank_for_height(NAN, 0, &q));
    CHECK(!yz_crank_for_height(0, 0.2f, &q));
    CHECK(!yz_guide_pitch(0.04f, &pitch));
}

static void calibration(void)
{
    YzConfig cfg;
    YzMotion m;
    YzSim s;
    YzPreview view;
    YzTuning t = yz_tuning_defaults();
    CHECK(yz_board_profile(&cfg));
    CHECK(cfg.wheel[WHEEL_FRONT_RIGHT].id == 1 && cfg.wheel[WHEEL_FRONT_LEFT].id == 2);
    CHECK(cfg.wheel[WHEEL_REAR_LEFT].id == 3 && cfg.wheel[WHEEL_REAR_RIGHT].id == 4);
    cfg.groups = 0;
    CHECK(!yz_motion_init(&m, &cfg, &t));
    CHECK(!yz_motion_frames(&view, &(YzDevices){0}, &m) && view.count == 0);
    CHECK(yz_sim_init(&s, YZ_ALL, 0));
    cfg = s.motion.core.cfg;
    CHECK(!yz_motion_init(&m, &cfg, &t));
    t = s.motion.tune;
    t.leg_lag_rad = .02f; /* larger than the maximum lead */
    CHECK(!yz_motion_init(&m, &cfg, &t));
    t = s.motion.tune;
    t.track_lag_radps = NAN;
    CHECK(!yz_motion_init(&m, &cfg, &t));
    t = s.motion.tune;
    t.lag_ms = cfg.feedback_ms;
    CHECK(!yz_motion_init(&m, &cfg, &t));
    t = s.motion.tune;
    t.crawl_accel_mps2 = 0;
    CHECK(!yz_motion_init(&m, &cfg, &t));
    t = s.motion.tune;
    t.release_nm = t.contact_nm;
    CHECK(!yz_motion_init(&m, &cfg, &t));
    t = s.motion.tune;
    t.home_rad = -0.9948377f; /* -57°，导轮承重时后轴高度不足 */
    CHECK(!yz_motion_init(&m, &cfg, &t));
    t.home_rad = -0.678947f;
    CHECK(!yz_motion_init(&m, &cfg, &t));
    t = s.motion.tune;
    cfg.leg[0].min_rad = -1.65f;
    CHECK(yz_motion_init(&s.motion, &cfg, &t));
    s.pilot.sb = YZ_UP;
    s.pilot.sc = YZ_UP;
    advance(&s, 24);
    s.pilot.sa = true;
    advance(&s, 24);
    CHECK(s.motion.reason == YZ_NO_LEGS);
    off(&s);
    CHECK(!yz_motion_init(&s.motion, NULL, &t) && !s.motion.core.out.active);
}

static void wheel_power(void)
{
    YzSim s;
    arm(&s, YZ_WHEELS, YZ_DOWN, 0);
    YzPowerModel *p = &s.motion.tune.wheel_power;
    YzPowerReport r;
    YzChassis c = s.motion.core;
    CHECK(!yz_power_valid(NULL));
    CHECK(!yz_power_valid(&(YzPowerModel){51, 1, 1, 1}));
    CHECK(!yz_power_valid(&(YzPowerModel){50, 50, 1, 1}));
    CHECK(!yz_power_valid(&(YzPowerModel){50, 1, INFINITY, 1}));
    CHECK(!yz_power_valid(&(YzPowerModel){50, 1, 1, NAN}));
    CHECK(!yz_limit_wheels(p, &c, &s.fb, 0, &r));
    for (unsigned i = 0; i < 4; ++i) {
        s.fb.wheel[i].speed = i < 2 ? 3000 : -3000;
        c.out.current[i] = i % 2 ? 3000 : -1500;
    }
    CHECK(yz_limit_wheels(p, &c, &s.fb, 0.004f, &r));
    NEAR(r.requested_w, 126.5f, 0.001f);
    CHECK(r.scale > 0 && r.scale < 1 && r.estimated_w <= 50 && r.estimated_w > 49.90f);
    CHECK(c.out.current[0] < 0 && c.out.current[1] > 0);
    CHECK(abs(2 * c.out.current[0] + c.out.current[1]) <= 1);
    s.fb.wheel[2].speed = NAN;
    CHECK(!yz_limit_wheels(p, &c, &s.fb, 0.004f, &r));
    p->budget_w = 15;
    s.pilot.ch[2] = 660;
    unsigned limited = 0;
    for (unsigned i = 0; i < 750; ++i) {
        advance(&s, YZ_TICK_MS);
        CHECK(s.motion.stage == YZ_DRIVE);
        CHECK(s.motion.power.estimated_w <= 15.0001f);
        if (s.motion.power.scale >= 1) continue;
        ++limited;
        for (unsigned j = 0; j < 4; ++j) {
            const PID_HandleTypeDef *pid = &s.motion.core.pi[j].PID;
            CHECK(!pid->OutputFeedbackPending);
            CHECK(pid->AppliedOutput == s.plant.current[j]);
            CHECK(fabsf(pid->Integral) <= pid->Init.IntegralLimit);
        }
    }
    CHECK(limited > 300);
    p->motion_w = NAN;
    advance(&s, YZ_TICK_MS);
    CHECK(s.motion.reason == YZ_POWER);
    off(&s);
}

static void basic(void)
{
    const int directions[][3] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
    for (unsigned i = 0; i < 6; ++i) {
        const int *v = directions[i];
        YzSim s;
        arm(&s, YZ_WHEELS, YZ_DOWN, 0);
        s.pilot.ch[2] = 660*v[0];
        s.pilot.ch[3] = 660*v[1];
        s.pilot.ch[0] = 660*v[2];
        advance(&s, 12);
        CHECK(fabsf(s.motion.body.ForwardMps) <= 0.0181f);
        advance(&s, 1988);
        NEAR(s.plant.speed.ForwardMps, (float)v[0], 0.05f);
        NEAR(s.plant.speed.LeftMps, (float)v[1], 0.05f);
        NEAR(s.plant.speed.YawRadps, 1.5f * v[2], 0.08f);
        CHECK(s.motion.stage == YZ_DRIVE && s.frames.count == 1);
        s.pilot.sa = false;
        advance(&s, 12);
        off(&s);
    }
    YzSim s;
    arm(&s, YZ_ALL, YZ_DOWN, 0);
    s.pilot.ch[2] = s.pilot.ch[3] = 660;
    advance(&s, 1700);
    NEAR(hypotf(s.motion.body.ForwardMps, s.motion.body.LeftMps), 1, 1e-5f);
    CHECK(s.plant.speed.ForwardMps > .53f && s.plant.speed.LeftMps > .53f);
    s.pilot.ch[0] = 660;
    advance(&s, 1400);
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
        CHECK(fabsf(s.motion.core.out.rotor_rpm[i]) <= 3000.01f);
    s.pilot.sb = YZ_UP;
    advance(&s, 12);
    CHECK(s.motion.reason == YZ_INTERLOCK);
    off(&s);
}

static void interlock(void)
{
    YzSim s;
    CHECK(yz_sim_init(&s, YZ_WHEELS, 0));
    s.pilot.sa = true;
    advance(&s, 36);
    CHECK(s.motion.reason == YZ_INTERLOCK);
    off(&s);
    s.pilot.sa = false;
    advance(&s, 12);
    s.pilot.ch[2] = 660;
    s.pilot.sa = true;
    advance(&s, 12);
    CHECK(s.motion.reason == YZ_INTERLOCK);
    off(&s);
    CHECK(yz_sim_init(&s, YZ_WHEELS, 0));
    s.pilot.sb = YZ_UP;
    advance(&s, 24);
    s.pilot.sa = true;
    advance(&s, 24);
    CHECK(s.motion.reason == YZ_NO_LEGS);
    off(&s);
    arm(&s, YZ_ALL, YZ_DOWN, 0);
    s.pilot.ch[2] = 660;
    advance(&s, 120);
    uint32_t last = s.radio.stamp_ms;
    s.pilot.flags = 4;
    while (s.now - last < 96) advance(&s, 4);
    CHECK(s.motion.stage == YZ_DRIVE);
    advance(&s, 4);
    CHECK(s.now - last == 100 && s.motion.reason == YZ_LINK);
    off(&s);
    s.pilot.flags = 0;
    advance(&s, 180);
    CHECK(s.motion.stage == YZ_FAULT);
    off(&s);
    s.pilot.ch[2] = 0;
    s.pilot.sa = false;
    advance(&s, 24);
    s.pilot.sa = true;
    advance(&s, 24);
    CHECK(s.motion.stage == YZ_DRIVE);
    s.pilot.flags = 8;
    advance(&s, 12);
    CHECK(s.motion.reason == YZ_LINK);
    off(&s);

    /* 同一次空闲中断中失控后紧跟正常帧，也必须看到断点。 */
    arm(&s, YZ_ALL, YZ_DOWN, 0);
    uint8_t p[25];
    yz_sbus(&s.pilot, p);
    p[23] = 8;
    CHECK(!yz_radio_feed(&s.radio, p, 25, s.now));
    p[23] = 0;
    CHECK(yz_radio_feed(&s.radio, p, 25, s.now));
    advance(&s, 4);
    CHECK(s.motion.stage == YZ_FAULT);
    off(&s);
    arm(&s, YZ_WHEELS, YZ_DOWN, 0);
    s.mute_wheel = 2;
    advance(&s, 28);
    CHECK(s.motion.stage == YZ_DRIVE);
    advance(&s, 4);
    CHECK(s.motion.core.state == YZ_FEEDBACK_LOST);
    off(&s);

    CHECK(yz_sim_init(&s, YZ_ALL, 0));
    s.now = UINT32_MAX - 31;
    advance(&s, 24);
    s.pilot.sa = true;
    advance(&s, 64);
    CHECK(s.motion.stage == YZ_DRIVE && s.now == 56);
    s.now += 20;
    advance(&s, 4);
    CHECK(s.motion.reason == YZ_INTERLOCK);
    off(&s);
}

static void manual(void)
{
    YzSim s;
    arm(&s, YZ_ALL, YZ_MIDDLE, 0);
    s.pilot.ch[1] = s.pilot.ch[2] = 540;
    advance(&s, 120);
    NEAR(s.plant.q[0], s.motion.tune.home_rad, .001f);
    s.pilot.sd = true;
    advance(&s, 900);
    CHECK(s.plant.q[0] < -1.05f && s.plant.speed.ForwardMps > 0.05f);
    CHECK(s.plant.pulley[0] > 1 && s.plant.pulley[1] > 1);
    s.pilot.sd = false;
    advance(&s, 24);
    float hold = s.plant.q[0];
    advance(&s, 600);
    NEAR(s.plant.q[0], hold, .001f);
    NEAR(s.plant.pulley[0], 0, .001f);
    CHECK(s.motion.core.out.current[0] == 0);
    s.pilot.ch[1] = -660; /* 收回 */
    s.pilot.ch[2] = 0;
    s.pilot.sd = true;
    advance(&s, 1400);
    NEAR(s.plant.q[0], s.motion.tune.home_rad, .001f);
}

static void steps(void)
{
    YzSim s;
    CHECK(yz_sim_init(&s, YZ_ALL, 0));
    s.no_ack = true;
    s.pilot.sb = YZ_UP;
    advance(&s, 24);
    s.pilot.sa = true;
    advance(&s, 24);
    CHECK(s.motion.stage == YZ_STARTING && s.frames.frame[2].data[7] == 0xfc);
    advance(&s, 500);
    CHECK(s.motion.reason == YZ_START_TIMEOUT);
    off(&s);

    arm(&s, YZ_ALL, YZ_UP, .2f);
    s.stuck_leg = s.pilot.sd = true;
    until(&s, YZ_FAULT, 2500);
    CHECK(s.motion.reason == YZ_LEG_LAG && s.motion.lagged_dm == 8);
    CHECK(s.plant.max_skew < 0.020f);
    off(&s);
    arm(&s, YZ_ALL, YZ_UP, .2f);
    s.plant.q[1] -= .05f;
    advance(&s, 4);
    CHECK(s.motion.reason == YZ_SKEW);
    off(&s);
    arm(&s, YZ_ALL, YZ_UP, .2f);
    s.pilot.sd = s.stalled = true;
    until(&s, YZ_FAULT, 6000);
    CHECK(s.motion.reason == YZ_TIMEOUT);
    off(&s);
    arm(&s, YZ_ALL, YZ_UP, .2f);
    s.pilot.sd = s.no_contact = true;
    until(&s, YZ_FAULT, 6000);
    CHECK(s.motion.reason == YZ_TRAVEL);
    off(&s);
    arm(&s, YZ_ALL, YZ_UP, .2f);
    s.pilot.sd = true;
    until(&s, YZ_LIFT, 2000);
    s.high_load = true;
    until(&s, YZ_FAULT, 6000);
    CHECK(s.motion.reason == YZ_TRAVEL);
    off(&s);

    arm(&s, YZ_ALL, YZ_UP, .2f);
    s.pilot.sd = true;
    until(&s, YZ_LIFT, 2200);
    advance(&s, 400);
    s.pilot.sd = false;
    advance(&s, 60);
    float held = s.plant.q[0];
    advance(&s, 360);
    NEAR(s.plant.q[0], held, 0.001f);
    CHECK(s.motion.stage == YZ_LIFT && s.motion.paused && !s.plant.current[0]);
    s.pilot.sd = true;
    until(&s, YZ_CROSS, 3800);
    advance(&s, 1000);
    s.pilot.sd = false;
    advance(&s, 500);
    s.pilot.sd = true;
    until(&s, YZ_CONFIRM, 3500);
    advance(&s, 1600);
    CHECK(s.motion.stage == YZ_CONFIRM && yz_sim_support(&s.plant));
    CHECK(s.plant.x > 0.25f && s.plant.x < 0.285f);
    s.pilot.sd = false;
    advance(&s, 300);
    CHECK(s.motion.stage == YZ_CONFIRM && s.motion.confirmed_down);
    s.pilot.sd = true;
    until(&s, YZ_VERIFY, 5000);
    CHECK(s.plant.rolled && s.plant.crossed);
    advance(&s, 600);
    CHECK(s.motion.stage == YZ_VERIFY);
    s.pilot.sd = false;
    advance(&s, 24);
    s.pilot.sd = true;
    until(&s, YZ_DONE, 40);
    advance(&s, 700);
    CHECK(s.motion.stage == YZ_DONE && !s.plant.current[0]);

    arm(&s, YZ_ALL, YZ_UP, .2f);
    s.pilot.sd = true;
    until(&s, YZ_CROSS, 4300);
    s.wheel_grip = 0.75f;
    until(&s, YZ_CONFIRM, 3300);
    CHECK(!yz_sim_support(&s.plant));
    advance(&s, 1500);
    CHECK(s.motion.stage == YZ_CONFIRM);
    s.mute_radio = true;
    advance(&s, 120);
    CHECK(s.motion.reason == YZ_LINK);
    off(&s);
}

static void step_guards(void)
{
    YzSim s;
    /* Missing any individual wheel must block the first DM enable, including rear right. */
    for (unsigned id = 1; id <= 4; ++id) {
        CHECK(yz_sim_init(&s, YZ_ALL, .2f));
        s.pilot.sb = s.pilot.sc = YZ_UP;
        s.mute_wheel = id;
        advance(&s, 24);
        s.pilot.sa = true;
        until(&s, YZ_FAULT, 24);
        CHECK(s.motion.reason == YZ_WHEELS_MISSING);
        CHECK(s.motion.missing_wheels == (1u << (id - 1)));
        off(&s);
        s.mute_wheel = 0;
        advance(&s, 48);
        CHECK(s.motion.stage == YZ_FAULT);
        off(&s);
    }
    for (unsigned id = 5; id <= 8; ++id) {
        arm(&s, YZ_ALL, YZ_UP, .2f);
        s.pilot.sd = true;
        until(&s, YZ_LIFT, 2200);
        s.mute_dm = id;
        advance(&s, 28);
        CHECK(s.motion.stage == YZ_LIFT);
        advance(&s, 4);
        CHECK(s.motion.reason == YZ_CONTROL && s.motion.core.state == YZ_FEEDBACK_LOST);
        off(&s);
    }
    arm(&s, YZ_ALL, YZ_UP, .2f);
    s.pilot.sd = s.stuck_both = true;
    until(&s, YZ_LIFT, 2200);
    until(&s, YZ_FAULT, 260);
    CHECK(s.motion.reason == YZ_LEG_LAG && s.motion.lagged_dm == 7);
    CHECK(s.plant.max_skew < .001f);
    off(&s);
    s.pilot.sa = s.pilot.sd = s.stuck_both = false;
    advance(&s, 24);
    CHECK(s.motion.stage == YZ_READY && !s.motion.lagged_dm);

    arm(&s, YZ_ALL, YZ_MIDDLE, 0);
    s.pilot.ch[1] = 660;
    s.stuck_both = s.pilot.sd = true;
    until(&s, YZ_FAULT, 280);
    CHECK(s.motion.reason == YZ_LEG_LAG);
    off(&s);
    arm(&s, YZ_ALL, YZ_UP, .2f);
    s.stall_track = s.pilot.sd = true;
    until(&s, YZ_FAULT, 600);
    /* A jam from rest first trips the high torque guard during acceleration. */
    CHECK(s.motion.reason == YZ_CONTACT && !s.motion.free_running);
    CHECK(fabsf(s.fb.track[1].torque_nm) > s.motion.tune.contact_nm);
    off(&s);
    /* At steady speed the same jam trips the follow error on motor 6. */
    arm(&s, YZ_ALL, YZ_UP, .2f);
    s.pilot.sd = true;
    advance(&s, 600);
    CHECK(s.motion.stage == YZ_SEEK && s.motion.free_running);
    s.stall_track = true;
    until(&s, YZ_FAULT, 260);
    CHECK(s.motion.reason == YZ_TRACK_LAG && s.motion.lagged_dm == 6);
    off(&s);
    arm(&s, YZ_ALL, YZ_UP, .2f);
    s.high_load = s.pilot.sd = true;
    until(&s, YZ_FAULT, 600);
    CHECK(s.motion.reason == YZ_CONTACT && !s.motion.free_running);
    off(&s);
    arm(&s, YZ_ALL, YZ_UP, .2f);
    s.one_contact = s.pilot.sd = true;
    until(&s, YZ_FAULT, 2500);
    CHECK(s.motion.reason == YZ_CONTACT && s.motion.free_running);
    NEAR(s.plant.q[0], s.motion.tune.home_rad, .001f);
    off(&s);

    /* A short torque spike must not become a step, and a down/up pair while
     * moving a stick must not carry over to the next centred frame. */
    arm(&s, YZ_ALL, YZ_UP, .2f);
    s.pilot.sd = true;
    advance(&s, 600);
    s.high_load = true;
    advance(&s, 40);
    s.high_load = false;
    advance(&s, 40);
    CHECK(s.motion.stage == YZ_SEEK && s.motion.free_running && !s.motion.dwell_ms);
    until(&s, YZ_SETTLE, 7000);
    CHECK(!s.motion.settled);
    for (unsigned i = 0; i < 100 && !s.motion.settled; ++i) {
        advance(&s, 4);
        NEAR(s.motion.target[0], s.motion.raised[YZ_UP], .0001f);
    }
    CHECK(s.motion.settled && fabsf(s.plant.speed.ForwardMps) < .015f);
    until(&s, YZ_CONFIRM, 500);
    CHECK(yz_sim_support(&s.plant));
    s.pilot.sd = false;
    advance(&s, 120);
    CHECK(s.motion.confirmed_down);
    s.pilot.ch[0] = 660;
    s.pilot.sd = true;
    advance(&s, 24);
    s.pilot.ch[0] = 0;
    advance(&s, 240);
    CHECK(s.motion.stage == YZ_CONFIRM && !s.motion.confirmed_down);
    s.pilot.sd = false;
    advance(&s, 24);
    s.pilot.sd = true;
    until(&s, YZ_VERIFY, 5500);
    CHECK(s.plant.crossed);
    s.pilot.sd = false;
    advance(&s, 80);
    s.pilot.ch[3] = 660;
    s.pilot.sd = true;
    advance(&s, 24);
    s.pilot.ch[3] = 0;
    advance(&s, 120);
    CHECK(s.motion.stage == YZ_VERIFY && !s.motion.confirmed_down);
    s.pilot.sd = false;
    advance(&s, 24);
    s.pilot.sd = true;
    until(&s, YZ_DONE, 32);
}

static void transients(void)
{
    YzSim s;
    arm(&s, YZ_ALL, YZ_UP, .2f);
    s.pilot.sd = true;
    until(&s, YZ_CONFIRM, 8000);
    s.pilot.sd = false;
    advance(&s, 120);
    s.pilot.sd = true;
    until(&s, YZ_EXIT, 2500);
    s.wheel_grip = .1f;
    until(&s, YZ_VERIFY, 4000);
    advance(&s, 1600);
    CHECK(s.motion.stage == YZ_VERIFY && !s.plant.crossed && s.plant.rear_x < 0);
    CHECK(!s.plant.current[0]);
    for (unsigned i = 0; i < 2; ++i) {
        arm(&s, YZ_ALL, YZ_UP, .2f);
        s.pilot.sd = true;
        until(&s, YZ_LIFT, 2400);
        YzFrame f = {.bus = 1, .id = 0, .dlc = 8, .data = {i ? 0x05 : 0x85}};
        CHECK(yz_receive(&s.motion.core, &s.fb, &f, s.now));
        advance(&s, 8); /* 此时最新反馈已经恢复正常或正常失能 */
        CHECK(s.fb.dm_trip == f.data[0] && s.motion.reason == YZ_DM_FAULT);
        off(&s);
        s.pilot.sa = s.pilot.sd = false;
        advance(&s, 24);
        CHECK(!s.fb.dm_trip && s.motion.stage == YZ_READY);
    }
}

/* 一次 UART 空闲事件交付两帧，解锁或等待应答时都不能丢掉首帧的违规输入。 */
static void paired_unlock(void)
{
    for (unsigned waiting = 0; waiting < 2; ++waiting) {
        for (unsigned sd = 0; sd < 2; ++sd) {
            YzSim s;
            CHECK(yz_sim_init(&s, YZ_ALL, 0));
            advance(&s, 24);
            CHECK(s.motion.stage == YZ_READY);
            s.pilot.sa = true;
            if (waiting) {
                advance(&s, YZ_TICK_MS);
                CHECK(s.motion.stage == YZ_STARTING);
            }
            s.mute_radio = true;
            for (unsigned j = 0; j < 2; ++j) {
                uint8_t raw[ET08_FRAME_BYTES];
                s.pilot.sd = !j && sd;
                s.pilot.ch[2] = !j && !sd ? 660 : 0;
                yz_sbus(&s.pilot, raw);
                CHECK(yz_radio_feed(&s.radio, raw, sizeof raw, s.now + 1));
            }
            advance(&s, 12);
            CHECK(s.motion.stage == YZ_FAULT && s.motion.reason == YZ_INTERLOCK);
            off(&s);
        }
    }
}

/* 在同一时刻分别中断八路反馈、遥控链路、SA、SB、SC 或触发失控标志。 */
static void check_interruptions(const YzSim *at)
{
    for (unsigned k = 0; k < 13; ++k) {
        YzSim s = *at;
        CHECK(yz_bind(&s.devices, &s.motion.core.cfg, &s.bus[0], &s.bus[1]));
        if (k < 8) {
            if (k < 4) s.mute_wheel = k + 1;
            else s.mute_dm = k + 1;
            advance(&s, 28);
            CHECK(s.motion.stage != YZ_FAULT);
            advance(&s, 4);
            CHECK(s.motion.reason == YZ_CONTROL && s.motion.core.state == YZ_FEEDBACK_LOST);
        } else if (k == 8) {
            s.mute_radio = true;
            while (s.now - s.radio.stamp_ms < 96) advance(&s, 4);
            CHECK(s.motion.stage != YZ_FAULT);
            advance(&s, 4);
            CHECK(s.motion.reason == YZ_LINK);
        } else {
            if (k == 9) s.pilot.sa = false;
            if (k == 10) s.pilot.sb = YZ_DOWN;
            if (k == 11) s.pilot.sc = YZ_DOWN;
            if (k == 12) s.pilot.flags = 8;
            advance(&s, 12);
            CHECK(s.motion.reason == (k == 9 ? YZ_OK : k == 12 ? YZ_LINK : YZ_INTERLOCK));
        }
        off(&s);
        if (k == 9) {
            CHECK(s.motion.stage == YZ_LOCKED || s.motion.stage == YZ_READY);
            continue;
        }
        s.mute_radio = false;
        s.mute_wheel = s.mute_dm = s.pilot.flags = 0;
        s.pilot.sb = s.pilot.sc = YZ_UP;
        advance(&s, 40);
        CHECK(s.motion.stage == YZ_FAULT);
        off(&s);
        s.pilot.sa = s.pilot.sd = false;
        advance(&s, 12);
        CHECK(s.motion.stage == YZ_READY);
        off(&s);
    }
}

static void step_interruptions(void)
{
    YzSim s;
    arm(&s, YZ_ALL, YZ_UP, .2f);
    check_interruptions(&s);
    s.pilot.sd = true;
    for (YzStage stage = YZ_SEEK; stage <= YZ_DONE; ++stage) {
        until(&s, stage, 5500);
        check_interruptions(&s);
        if (stage == YZ_CONFIRM || stage == YZ_VERIFY) {
            s.pilot.sd = false;
            advance(&s, 120);
            check_interruptions(&s);
            s.pilot.sd = true;
        }
    }
    puts("200 mm step: 13 checkpoints x 13 interruptions");
}

int main(void)
{
    geometry();
    calibration();
    radio();
    basic();
    wheel_power();
    interlock();
    paired_unlock();
    manual();
    steps();
    step_guards();
    transients();
    step_interruptions();
    printf("YZ motion: %u checks passed\n", checks);
    return 0;
}
