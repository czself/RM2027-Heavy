#include "board/yz_port.h"
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Synthetic bench only. These addresses, signs, gains and limits are not a wiring plan. */
static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr, "%s:%d failed: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)
#define NEAR(x, y, e) CHECK(fabsf((x) - (y)) <= (e))

static YzConfig bench(void)
{
    YzConfig cfg;
    CHECK(yz_config_defaults(&cfg));
    cfg.groups = YZ_ALL;
    cfg.max_rotor_rpm = 4800;
    cfg.wheel_pi = (Chassis_SpeedControl_InitTypeDef){
        .Kp = 1.0f, .Ki = 2.0f, .CurrentLimit = 3200, .IntegralLimit = 500};
    cfg.max_track_radps = 8;
    cfg.leg_rate_radps = 1;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
        cfg.wheel[i] = (YzMotor){1, i + 1, (i == 0 || i == 3) ? -1 : 1};
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        cfg.track[i] = (YzDm){{2, i + 1, i ? -1 : 1}, 0x31 + i, {8, 12, 9}};
        cfg.leg[i] = (YzLeg){.dm = {{2, i + 3, i ? -1 : 1}, 0x33 + i, {8, 12, 9}},
            .zero_rad = 0.1f, .min_rad = -1.7f, .max_rad = -0.62f};
    }
    return cfg;
}

static YzFeedback sample(const YzConfig *cfg, uint32_t ms)
{
    YzFeedback fb = {0};
    const YzSample ok = {.stamp_ms = ms, .valid = true};
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) fb.wheel[i] = ok;
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        fb.track[i] = fb.leg[i] = ok;
        fb.leg[i].position_rad = cfg->leg[i].zero_rad - cfg->leg[i].dm.motor.sign * 0.7f;
    }
    return fb;
}

static void stopped(const YzChassis *c)
{
    CHECK(!c->out.active);
    for (int i = 0; i < WHEEL_COUNT; ++i) {
        CHECK(c->out.current[i] == 0 && c->out.rotor_rpm[i] == 0);
        CHECK(c->pi[i].PreviousTargetRPM == 0);
    }
    for (int i = 0; i < YZ_SIDES; ++i)
        CHECK(c->out.track_radps[i] == 0 && c->out.leg_rad[i] == 0);
}

static void idle(YzChassis *c, uint32_t now)
{
    YzCommand off = {.stamp_ms = now};
    CHECK(yz_step(c, now, &off, NULL) == YZ_IDLE);
    stopped(c);
}

static void geometry_test(void)
{
    MecanumWheel_InitTypeDef g;
    float q;
    CHECK(yz_flat_geometry(&g, &q));
    NEAR(g.WheelbaseM, 0.410711457f, 1e-6f);
    NEAR(g.TrackWidthM, 0.545f, 1e-6f);
    NEAR(q, -0.67894760f, 1e-5f);
    YzLegPose p;
    CHECK(yz_leg_pose(q, &p));
    NEAR(p.axle.z, -0.120f, 1e-6f);
    CHECK(yz_leg_pose(-0.72218482f, &p));
    NEAR(p.crank.x, 0.07428597f, 1e-6f);
    NEAR(p.coupler.z, -0.07040245f, 1e-6f);
    NEAR(p.axle.x, -0.21166833f, 1e-6f);
    NEAR(p.axle.z, -0.13161092f, 1e-6f);
    CHECK(!yz_leg_pose(NAN, &p) && !yz_leg_pose(0, &p));
    CHECK(!yz_leg_pose(q, NULL) && !yz_flat_geometry(NULL, NULL));
    for (int i = 0; i <= 100; ++i) {
        CHECK(yz_leg_pose(-0.62f - 0.01f * i, &p));
        NEAR(hypotf(p.coupler.x + .210f, p.coupler.z - .015f), .206f, 2e-6f);
    }
    for (int x = -3; x <= 3; ++x) for (int y = -3; y <= 3; ++y)
    for (int z = -3; z <= 3; ++z) {
        ChassisVelocity_TypeDef v = {x * 0.35f, y * 0.55f, z * 0.7f}, actual;
        WheelSpeed_TypeDef w;
        CHECK(MecanumWheel_Inverse(&g, &v, &w));
        CHECK(MecanumWheel_Forward(&g, &w, &actual));
        NEAR(actual.ForwardMps, v.ForwardMps, 1e-5f);
        NEAR(actual.LeftMps, v.LeftMps, 1e-5f);
        NEAR(actual.YawRadps, v.YawRadps, 1e-5f);
    }
    const ChassisVelocity_TypeDef left = {0, 1, 0}, spin = {0, 0, 1};
    WheelSpeed_TypeDef w;
    CHECK(MecanumWheel_Inverse(&g, &left, &w));
    CHECK(w.Radps[WHEEL_FRONT_RIGHT] > 0 && w.Radps[WHEEL_FRONT_LEFT] < 0);
    CHECK(w.Radps[WHEEL_REAR_LEFT] > 0 && w.Radps[WHEEL_REAR_RIGHT] < 0);
    CHECK(MecanumWheel_Inverse(&g, &spin, &w));
    NEAR(w.Radps[WHEEL_FRONT_RIGHT], 0.47785573f / 0.07625f, 1e-5f);
    CHECK(w.Radps[WHEEL_REAR_LEFT] < 0 && w.Radps[WHEEL_REAR_RIGHT] > 0);
}

static void config_test(void)
{
    YzConfig cfg;
    YzChassis c;
    CHECK(yz_config_defaults(&cfg));
    CHECK(yz_init(&c, &cfg) == YZ_UNCONFIGURED);
    CHECK(yz_step(&c, 1, NULL, NULL) == YZ_UNCONFIGURED);
    stopped(&c);
    cfg.groups = YZ_ALL;
    CHECK(yz_init(&c, &cfg) == YZ_INVALID_CONFIG);
    CHECK(yz_init(NULL, &cfg) == YZ_INVALID_CONFIG);
    const YzConfig ok = bench();
    CHECK(yz_init(&c, &ok) == YZ_NEED_STOP);
#define BAD(field, value) do { cfg = ok; cfg.field = (value); \
    CHECK(yz_init(&c, &cfg) == YZ_INVALID_CONFIG); stopped(&c); } while (0)
    BAD(wheel[3].id, 1);
    BAD(wheel[3].id, 9);
    BAD(wheel[2].sign, 0);
    BAD(track[0].motor.bus, 1); /* 0x201 aliases M3508 RX */
    BAD(track[1].master_id, 0x31);
    BAD(leg[1].dm.master_id, 0x201);
    BAD(leg[0].dm.motor.id, 1);
    BAD(track[0].range.PositionMaxRad, NAN);
    BAD(leg[0].dm.range.TorqueMaxNm, 0);
    BAD(leg[0].max_rad, 0.0f);
    BAD(leg[1].zero_rad, INFINITY);
    BAD(leg_rate_radps, 13);
    BAD(geometry.WheelRadiusM, 0);
    BAD(geometry.WheelbaseM, -1);
    BAD(wheel_pi.CurrentLimit, 20000);
    BAD(max_rotor_rpm, INFINITY);
    BAD(max_step_ms, 0);
    BAD(max_track_radps, 30);
    BAD(groups, 0x80u);
#undef BAD
    cfg = ok;
    cfg.groups = YZ_WHEELS;
    cfg.track[0].motor.sign = 0;
    CHECK(yz_init(&c, &cfg) == YZ_NEED_STOP);
    idle(&c, 15);
    YzCommand cmd = {.groups = YZ_TRACKS, .stamp_ms = 16};
    CHECK(yz_step(&c, 16, &cmd, NULL) == YZ_BAD_COMMAND);
}

static void can_test(void)
{
    YzConfig cfg = bench();
    YzChassis c;
    YzFeedback fb = {0};
    CHECK(yz_init(&c, &cfg) == YZ_NEED_STOP);
    YzFrame f = {1, 8, 0x202, {0x1f, 0xff, 0xfb, 0x2e}};
    CHECK(yz_receive(&c, &fb, &f, 7));
    CHECK(fb.wheel[WHEEL_FRONT_LEFT].speed == -1234 && fb.wheel[1].stamp_ms == 7);
    f.bus = 2;
    CHECK(!yz_receive(&c, &fb, &f, 8));
    f.bus = 1;
    f.dlc = 7;
    CHECK(!yz_receive(&c, &fb, &f, 9));
    f.dlc = 8;
    f.data[0] = 0x20;
    CHECK(!yz_receive(&c, &fb, &f, 10));
    CHECK(fb.wheel[1].stamp_ms == 7);
    f = (YzFrame){2, 8, 0x33, {0x13, 0xff, 0xff, 0x00, 0x0f, 0xff}};
    CHECK(yz_receive(&c, &fb, &f, 11));
    CHECK(!fb.leg[0].fault && fb.leg[0].position_rad == 8);
    CHECK(fb.leg[0].speed == -12 && fb.leg[0].torque_nm == 9);
    f.data[0] = 0x14;
    CHECK(!yz_receive(&c, &fb, &f, 12));
    CHECK(fb.leg[0].stamp_ms == 11);
    f.id = 0x32;
    f.data[0] = 0xb2;
    CHECK(yz_receive(&c, &fb, &f, 13));
    CHECK(fb.track[1].fault && fb.track[1].valid && fb.track[1].stamp_ms == 13);
}

/* CAN1 容纳四轮 1..4、履带 5/6、后腿 7/8 的候选接法。反馈号为测试值。 */
static void shared_bus_test(void)
{
    YzConfig cfg = bench();
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        cfg.track[i].motor.bus = cfg.leg[i].dm.motor.bus = 1;
        cfg.track[i].motor.id = 5 + i;
        cfg.leg[i].dm.motor.id = 7 + i;
    }
    YzChassis c;
    CHECK(yz_init(&c, &cfg) == YZ_NEED_STOP);
    CAN_HandleTypeDef can1 = {1}, can2 = {2};
    YzDevices dev;
    CHECK(yz_bind(&dev, &c.cfg, &can1, &can2));
    c.state = YZ_RUNNING;
    c.out.active = YZ_ALL;
    YzPreview plan;
    CHECK(yz_preview(&plan, &dev, &c) && plan.count == 5);
    const uint16_t command_ids[] = {0x200, 0x205, 0x107, 0x206, 0x108};
    for (unsigned i = 0; i < plan.count; ++i)
        CHECK(plan.frame[i].bus == 1 && plan.frame[i].id == command_ids[i]);
    YzFeedback fb = {0};
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        YzFrame f = {1, 8, 0x201 + i, {0, 0, 0, 10 + i}};
        CHECK(yz_receive(&c, &fb, &f, 9) && fb.wheel[i].speed == 10 + i);
        f.id = 0x31 + i;
        f.data[0] = 0x15 + i;
        CHECK(yz_receive(&c, &fb, &f, 10));
        CHECK((i < 2 ? fb.track[i].stamp_ms : fb.leg[i - 2].stamp_ms) == 10);
        f.data[0] = 0x11 + i;
        CHECK(!yz_receive(&c, &fb, &f, 11));
    }
    cfg.leg[0].dm.master_id = 0;
    CHECK(yz_can_validate(&cfg));
    cfg.leg[1].dm.master_id = 0;
    CHECK(!yz_can_validate(&cfg));
    cfg.leg[1].dm.master_id = 0x205;
    CHECK(!yz_can_validate(&cfg));
}

static void drive_test(void)
{
    YzConfig cfg = bench();
    YzChassis c;
    YzFeedback fb = sample(&cfg, 101);
    YzCommand cmd = {.groups = YZ_ALL, .stamp_ms = 101, .body = {1, 0, 0},
                     .pulley_radps = {2, 2}, .crank_rad = {-1, -1}};
    CHECK(yz_init(&c, &cfg) == YZ_NEED_STOP);
    CHECK(yz_step(&c, 99, &cmd, &fb) == YZ_COMMAND_LOST); /* future packet */
    idle(&c, 100);
    CHECK(yz_step(&c, 101, &cmd, &fb) == YZ_RUNNING);
    CHECK(c.out.active == YZ_ALL);
    const float rpm = YZ_RADPS_TO_RPM * YZ_P19_REDUCTION / YZ_WHEEL_RADIUS_M;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        NEAR(c.out.rotor_rpm[i], rpm * cfg.wheel[i].sign, 0.01f);
        CHECK(c.out.current[i] * cfg.wheel[i].sign > 0);
        fb.wheel[i].speed = c.out.rotor_rpm[i];
    }
    NEAR(c.out.track_radps[0], -4, 1e-5f);
    NEAR(c.out.track_radps[1], 4, 1e-5f);
    NEAR(c.out.leg_rad[0], -0.601f, 1e-5f);
    NEAR(c.out.leg_rad[1], 0.801f, 1e-5f);
    CHECK(yz_step(&c, 102, &cmd, &fb) == YZ_RUNNING); /* hold a fresh command */
    NEAR(c.out.measured.ForwardMps, 1, 1e-5f);
    NEAR(c.out.measured.LeftMps, 0, 1e-5f);
    NEAR(c.out.measured.YawRadps, 0, 1e-5f);
    cmd.stamp_ms = 103;
    cmd.body = (ChassisVelocity_TypeDef){9,3,0};
    cmd.pulley_radps[0] = 10;
    CHECK(yz_step(&c, 103, &cmd, &fb) == YZ_RUNNING);
    NEAR(c.out.rotor_rpm[0], -4800, 0.01f);
    NEAR(c.out.rotor_rpm[1], 2400, 0.01f);
    NEAR(c.out.track_radps[0], -8, 0.001f);
    NEAR(c.out.track_radps[1], 1.6f, 0.001f);
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) CHECK(abs(c.out.current[i]) <= 3200);
    cmd.groups = YZ_WHEELS;
    CHECK(yz_step(&c, 104, &cmd, &fb) == YZ_BAD_COMMAND);
    stopped(&c);
    idle(&c, 105);
    cmd.stamp_ms = 106;
    fb.leg[0].valid = false;
    CHECK(yz_step(&c, 106, &cmd, &fb) == YZ_RUNNING); /* inactive feedback ignored */
    cmd.body.ForwardMps = NAN;
    CHECK(yz_step(&c, 107, &cmd, &fb) == YZ_BAD_COMMAND);
    stopped(&c);
}

static void fault_test(void)
{
    YzConfig cfg = bench();
    YzChassis c;
    YzFeedback fb = sample(&cfg, 1);
    YzCommand cmd = {.groups = YZ_WHEELS, .stamp_ms = 1, .body = {0.4f,0,0}};
    CHECK(yz_init(&c, &cfg) == YZ_NEED_STOP);
    CHECK(yz_step(&c, 1, &cmd, &fb) == YZ_NEED_STOP);
    idle(&c, 2);
    cmd.stamp_ms = 3;
    CHECK(yz_step(&c, 3, &cmd, &fb) == YZ_RUNNING);
    for (unsigned ms = 4; ms <= 31; ++ms)
        CHECK(yz_step(&c, ms, &cmd, &fb) == YZ_RUNNING);
    CHECK(yz_step(&c, 32, &cmd, &fb) == YZ_FEEDBACK_LOST);
    stopped(&c);
    fb = sample(&cfg, 33);
    CHECK(yz_step(&c, 33, &cmd, &fb) == YZ_FEEDBACK_LOST);
    idle(&c, 34);
    cmd.stamp_ms = 35;
    fb.wheel[2].fault = true;
    CHECK(yz_step(&c, 35, &cmd, &fb) == YZ_MOTOR_FAULT);
    stopped(&c);
    idle(&c, 36);
    fb.wheel[2].fault = false;
    cmd.stamp_ms = 47;
    CHECK(yz_step(&c, 47, &cmd, &fb) == YZ_STEP_OVERRUN);
    idle(&c, 48);
    cmd.stamp_ms = 49;
    CHECK(yz_step(&c, 49, &cmd, &fb) == YZ_RUNNING);
    CHECK(yz_step(&c, 150, &cmd, &fb) == YZ_COMMAND_LOST);
    stopped(&c);
    CHECK(yz_init(&c, &cfg) == YZ_NEED_STOP);
    idle(&c, UINT32_MAX - 2);
    fb = sample(&cfg, UINT32_MAX);
    cmd.stamp_ms = UINT32_MAX;
    CHECK(yz_step(&c, 1, &cmd, &fb) == YZ_RUNNING);
    cmd.estop = true;
    CHECK(yz_step(&c, 2, &cmd, &fb) == YZ_ESTOP);
    stopped(&c);
    cmd.estop = false;
    cmd.stamp_ms = 3;
    CHECK(yz_step(&c, 3, &cmd, &fb) == YZ_ESTOP);
}

static void regression_test(void)
{
    YzConfig cfg = bench();
    YzChassis c;
    YzFeedback fb = sample(&cfg, 100);
    CHECK(yz_init(&c, &cfg) == YZ_NEED_STOP);
    YzCommand cmd = {.stamp_ms = 100, .estop = true};
    CHECK(yz_step(&c, 100, &cmd, &fb) == YZ_ESTOP);
    cmd = (YzCommand){.stamp_ms = 90};
    CHECK(yz_step(&c, 101, &cmd, &fb) == YZ_ESTOP);
    idle(&c, 102);
    cmd = (YzCommand){.groups = YZ_WHEELS, .stamp_ms = 95};
    CHECK(yz_step(&c, 103, &cmd, &fb) != YZ_RUNNING);
    stopped(&c);
    idle(&c, 104);
    cmd = (YzCommand){.groups = YZ_LEGS, .stamp_ms = 105, .crank_rad = {-1,-1}};
    CHECK(yz_step(&c, 105, &cmd, &fb) == YZ_RUNNING);
    fb.leg[0].position_rad -= 0.15f;
    CHECK(yz_step(&c, 106, &cmd, &fb) == YZ_LEG_LIMIT);
    stopped(&c);
    cfg.leg[0].max_rad = 0.9f;
    CHECK(yz_init(&c, &cfg) == YZ_INVALID_CONFIG);
}

/* Exercise real decoders -> controller -> motor address bindings -> RAM frames.
 * A single wheel disappears after wraparound. Reception alone must not rearm. */
static void pipeline_test(void)
{
    YzConfig cfg = bench();
    YzChassis c;
    YzDevices dev;
    YzPreview plan;
    CAN_HandleTypeDef can1 = {1}, can2 = {2};
    YzFeedback fb = {0};
    CHECK(yz_init(&c, &cfg) == YZ_NEED_STOP);
    CHECK(yz_bind(&dev, &cfg, &can1, &can2));
    const uint32_t start = UINT32_MAX - 15;
    idle(&c, start);
    for (uint32_t tick = 1; tick <= 2000; ++tick) {
        uint32_t now = start + tick;
        for (unsigned i = 0; i < 4; ++i) {
            if (i == 2 && tick > 100 && tick <= 140) continue;
            const YzFrame wheel = {1, 8, 0x201 + i, {0, 0, 0, 0}};
            CHECK(yz_receive(&c, &fb, &wheel, now));
        }
        for (unsigned i = 0; i < 4; ++i) {
            YzFrame dm = {2, 8, 0x31 + i, {0x11 + i, 0x80, 0, 0x80, 8, 0}};
            if (i >= 2) {
                float angle = cfg.leg[i-2].zero_rad - 0.7f * cfg.leg[i-2].dm.motor.sign;
                unsigned raw = (unsigned)((angle / 8 + 1) * 32767.5f);
                dm.data[1] = (uint8_t)(raw >> 8);
                dm.data[2] = (uint8_t)raw;
            }
            CHECK(yz_receive(&c, &fb, &dm, now));
        }
        YzCommand cmd = {.stamp_ms = now, .groups = YZ_ALL, .body = {.5f,.2f,.1f},
                         .crank_rad = {-.72f,-.72f}, .pulley_radps = {1,2}};
        if (tick == 150) cmd.groups = 0;
        const YzState state = yz_step(&c, now, &cmd, &fb);
        if (tick >= 131 && tick <= 150) {
            CHECK(state == (tick == 150 ? YZ_IDLE : YZ_FEEDBACK_LOST));
            CHECK(!yz_preview(&plan, &dev, &c) && !plan.count);
            stopped(&c);
        } else {
            CHECK(state == YZ_RUNNING);
            CHECK(yz_preview(&plan, &dev, &c) && plan.count == 5);
            CHECK(plan.frame[0].bus == 1 && plan.frame[0].id == 0x200);
            CHECK(c.out.current[0] < 0 && c.out.current[1] > 0);
        }
    }
    cfg.wheel_pi.Kp = FLT_MAX;
    CHECK(yz_init(&c, &cfg) == YZ_NEED_STOP);
    idle(&c, 10);
    YzCommand cmd = {.stamp_ms = 11, .groups = YZ_WHEELS, .body = {1,0,0}};
    fb = sample(&cfg, 11);
    CHECK(yz_step(&c, 11, &cmd, &fb) == YZ_BAD_COMMAND);
    stopped(&c);
}

void port_checks(YzConfig cfg);

int main(void)
{
    geometry_test();
    config_test();
    can_test();
    shared_bus_test();
    drive_test();
    fault_test();
    regression_test();
    port_checks(bench());
    pipeline_test();
    printf("YZ chassis: %u checks passed\n", checks);
    return 0;
}
