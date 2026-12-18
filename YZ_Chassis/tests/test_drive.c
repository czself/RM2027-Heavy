#include "board/drive/yz_settings.h"
#include "yz_plant.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)

/* 实车，CAN1 电调 1 到 4。按每段出力记录的后半段逐轮取中位数。
 * 第一排来自架空 220508609156。落地采用 221215991141 的第 1、5、6 段，
 * 右转来自 221546051718。顺序是前进、后退、左转、右转。 */
static const float rpm[2][4][4] = {
    {{-208,205,209,-195}, {251,-264,-260,242}, {-358,-365,-360,-350}, {288,259,286,278}},
    {{-293.5f,262,278,-243.5f}, {334,-331,-344,318}, {-409,-415,-421,-398}, {297,286,278,290}}
};

static void measured(const YzConfig *cfg)
{
    for (unsigned set = 0; set < 2; ++set) {
        for (unsigned dir = 0; dir < 4; ++dir) {
            YzFeedback fb = {0};
            for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
                CHECK(cfg->wheel[i].bus == 1 && cfg->wheel[i].id == i + 1);
                fb.wheel[i] = (YzSample){.valid = true, .speed = rpm[set][dir][i]};
            }
            ChassisVelocity_TypeDef v;
            CHECK(yz_measure_wheels(cfg, &fb, &v));
            printf("set %u dir %u wheel estimate: %.4f %.4f %.4f\n",
                   set, dir, v.ForwardMps, v.LeftMps, v.YawRadps);
            const int sign = (dir & 1) ? -1 : 1;
            if (dir < 2) {
                CHECK(v.ForwardMps * sign > .07f && fabsf(v.YawRadps) < .05f);
            } else {
                CHECK(v.YawRadps * sign > .16f && fabsf(v.ForwardMps) < .02f);
            }
            CHECK(fabsf(v.LeftMps) < .02f);
        }
    }
}

/* 本车断电拨动履带时的反馈符号。下段向车尾对应大带轮前进。
 * 经过实际齿比再比较，防止在安装方向中重复计算外啮合反向。 */
static void track_orientation(const YzConfig *cfg)
{
    const int forward[YZ_SIDES] = { -1, 1 };
    for (unsigned side = 0; side < YZ_SIDES; ++side) {
        const YzMotor motor = cfg->track[side].motor;
        CHECK(motor.bus == 1 && motor.id == 5 + side);
        CHECK(motor.sign * yz_track_motor_radps(1.0f) * forward[side] > 0);
        CHECK(motor.sign * yz_track_motor_radps(-1.0f) * forward[side] < 0);
    }
}

static void advance(YzSim *s, unsigned ticks)
{
    const YzTuning *t = &s->motion.tune;
    while (ticks--) {
        ChassisVelocity_TypeDef before = s->motion.body;
        CHECK(yz_sim_tick(s));
        CHECK(s->motion.stage != YZ_FAULT);
        CHECK(s->frames.count == 1 && s->frames.frame[0].bus == 1);
        CHECK(s->frames.frame[0].id == 0x200 && s->frames.frame[0].dlc == 8);
        const YzOutput *o = &s->motion.core.out;
        for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
            CHECK(fabsf(o->rotor_rpm[i]) <= s->motion.core.drive_limit_rpm + .001f);
            CHECK(abs(s->plant.current[i]) <= 980 && s->plant.current[i] == o->current[i]);
        }
        if (s->motion.stage != YZ_DRIVE) continue;
        ChassisVelocity_TypeDef v = s->motion.body;
        CHECK(hypotf(v.ForwardMps, v.LeftMps) <= (s->motion.core.cfg.sc_speed ? .60f : t->speed_mps) + 1e-6f);
        CHECK(fabsf(v.YawRadps) <= (s->motion.core.cfg.sc_speed ? 1.20f : t->yaw_radps) + 1e-6f);
        CHECK(hypotf(v.ForwardMps - before.ForwardMps, v.LeftMps - before.LeftMps)
              <= t->accel_mps2 * .004f + 1e-6f);
        CHECK(fabsf(v.YawRadps - before.YawRadps) <= t->yaw_accel_radps2 * .004f + 1e-6f);
    }
}

static void mixed(YzSim *s, int x, int y, int w)
{
    s->pilot.ch[2] = x * 660;
    s->pilot.ch[3] = y * 660;
    s->pilot.ch[0] = w * 660;
    advance(s, 260);
    CHECK(s->motion.stage == YZ_DRIVE);
    const ChassisVelocity_TypeDef v = s->plant.speed;
    /* 从总线字节驱动的独立转子模型检查方向，混合时应等比例限幅。 */
    CHECK(x ? x * v.ForwardMps > .04f : fabsf(v.ForwardMps) < .01f);
    CHECK(y ? y * v.LeftMps > .04f : fabsf(v.LeftMps) < .01f);
    CHECK(w ? w * v.YawRadps > .08f : fabsf(v.YawRadps) < .02f);
    if (x && y) CHECK(fabsf(x * v.ForwardMps - y * v.LeftMps) < .01f);
    if (w && (x || y)) {
        float request = s->motion.tune.speed_mps / s->motion.tune.yaw_radps;
        CHECK(fabsf(hypotf(v.ForwardMps, v.LeftMps) / fabsf(v.YawRadps) - request) < .04f);
    }
    if (!x && !y && !w) {
        for (unsigned i = 0; i < WHEEL_COUNT; ++i) CHECK(!s->plant.current[i]);
    }
    if ((!x && !y && w) || (x && !y && !w)) {
        unsigned dir = w ? (w > 0 ? 2 : 3) : (x > 0 ? 0 : 1);
        for (unsigned i = 0; i < WHEEL_COUNT; ++i)
            CHECK(s->motion.core.out.rotor_rpm[i] * rpm[1][dir][i] > 0);
    }
}

#if YZ_STANDALONE_WHEELS
static void check_locked(YzSim *s, unsigned ticks)
{
    while (ticks--) {
        CHECK(yz_sim_tick(s));
        CHECK(s->motion.stage == YZ_FAULT && !s->motion.core.out.active);
        CHECK(s->frames.count == 1 && s->frames.frame->id == 0x200);
        for (unsigned i = 0; i < WHEEL_COUNT; ++i) CHECK(!s->plant.current[i]);
    }
}

static void unlock(YzSim *s)
{
    s->pilot = (YzPilot){.sb = YZ_DOWN, .sc = YZ_DOWN};
    for (unsigned i = 0; i < 12; ++i) CHECK(yz_sim_tick(s));
    CHECK(s->motion.stage == YZ_READY);
    s->pilot.sa = true;
    advance(s, 12);
    CHECK(s->motion.stage == YZ_DRIVE);
}

static void drive_recovery(const YzSim *source)
{
    YzSim sim = *source;
    YzSim *s = &sim;
    CHECK(yz_bind(&s->devices, &s->motion.core.cfg, &s->bus[0], &s->bus[1]));
    unlock(s);
    s->pilot.ch[2] = 660;
    advance(s, 80);
    /* 单个半圈跳点、非法角度都不能改写原基准或给旧数据续期。 */
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        YzEncoder old = s->fb.encoder[i];
        uint32_t stamp = s->fb.wheel[i].stamp_ms;
        unsigned raw = old.raw ^ 4096u;
        YzFrame f = {.bus = 1, .dlc = 8, .id = 0x201 + i,
            .data = {raw >> 8, raw, 0, 0, 0, 0, 22, 0}};
        CHECK(!yz_receive(&s->motion.core, &s->fb, &f, s->now + 1));
        f.data[0] = 0x20;
        CHECK(!yz_receive(&s->motion.core, &s->fb, &f, s->now + 2));
        CHECK(s->fb.wheel[i].stamp_ms == stamp && s->fb.rejected_angles[i] == 2);
        CHECK(s->fb.encoder[i].raw == old.raw && s->fb.encoder[i].counts == old.counts);
        CHECK(s->fb.encoder[i].epoch == s->motion.core.wheel_axis[i].epoch);
        advance(s, 2);
        CHECK(s->fb.encoder[i].epoch == old.epoch && s->fb.encoder[i].counts != old.counts);
    }
    /* 坏角度不能遮住同帧过流。 */
    YzFrame bad = {.bus = 1, .dlc = 8, .id = 0x204, .data = {255,255,0,0,7,0,25,0}};
    CHECK(yz_receive(&s->motion.core, &s->fb, &bad, s->now + 1));
    check_locked(s, 3);
    CHECK(s->fb.wheel_trip == 8);
    unlock(s);
    s->mute_wheel = 4;
    bad.data[4] = 0;
    for (unsigned i = 0; i < 3; ++i) {
        CHECK(!yz_receive(&s->motion.core, &s->fb, &bad, s->now + 1));
        CHECK(yz_sim_tick(s));
    }
    CHECK(s->motion.stage == YZ_FAULT && !s->motion.core.out.active);
    s->mute_wheel = 0;
    unlock(s);
    /* 对角线旁的一点偏差曾让右前轮产生约 33 rpm 残量，随后误判堵转。 */
    s->pilot.ch[2] = -660;
    s->pilot.ch[3] = 580;
    s->stuck_wheel = 1;
    advance(s, 300);
    CHECK(s->motion.stage == YZ_DRIVE && !s->plant.current[0] && !s->plant.current[2]);
    CHECK(s->plant.rpm[1] < -100 && s->plant.rpm[3] > 100);
    s->pilot.ch[3] = 0;
    s->pilot.ch[2] = 660;
    for (int i = 0; i < 120 && s->motion.stage == YZ_DRIVE; ++i) CHECK(yz_sim_tick(s));
    CHECK(s->motion.stage == YZ_FAULT && s->motion.core.stalled_id == 1);
    check_locked(s, 3);
    unlock(s);
    /* 小幅直行仍保留微动。短时不动不误停，持续卡死不能一直积累电流。 */
    s->pilot.ch[2] = 150;
    advance(s, 100);
    CHECK(s->motion.stage == YZ_DRIVE && s->motion.core.wheel_axis[0].nominal < 0);
    for (unsigned i = 0; i < 65 && s->motion.stage == YZ_DRIVE; ++i) CHECK(yz_sim_tick(s));
    CHECK(s->motion.stage == YZ_FAULT && s->motion.core.stalled_id == 1);
    puts("PASS: isolated angle outliers, same-frame trip, missing data, diagonal and sustained stalls");
}

static void speed_and_turns(const YzSim *source)
{
    YzSim sim = *source;
    YzSim *s = &sim;
    CHECK(yz_bind(&s->devices, &s->motion.core.cfg, &s->bus[0], &s->bus[1]));
    unlock(s);
    const YzSwitch switches[] = {YZ_DOWN, YZ_MIDDLE, YZ_UP, YZ_DOWN};
    const float speeds[] = {.18f, .36f, .60f, .18f};
    const float rates[] = {.4f, .8f, 1.2f, .4f};
    const float limits[] = {430, 870, 1450, 430};
    for (unsigned turning = 0; turning <= 1; ++turning) {
        s->pilot.ch[2] = turning ? 0 : 660;
        s->pilot.ch[0] = turning ? 660 : 0;
        for (unsigned k = 0; k < 4; ++k) {
            s->pilot.sb = s->pilot.sc = switches[k];
            for (unsigned n = 0; n < 300; ++n) {
                float prev = s->motion.core.drive_limit_rpm;
                advance(s, 1);
                CHECK(fabsf(prev - s->motion.core.drive_limit_rpm) < 9.0f);
            }
            CHECK(s->motion.stage == YZ_DRIVE && s->motion.mode == YZ_DOWN);
            CHECK(s->motion.core.drive_limit_rpm == limits[k]);
            const float ref = turning ? s->motion.body.YawRadps : s->motion.body.ForwardMps;
            const float actual = turning ? s->plant.speed.YawRadps : s->plant.speed.ForwardMps;
            CHECK(fabsf(ref - (turning ? rates[k] : speeds[k])) < 1e-5f);
            CHECK(actual > .75f * ref);
            printf("SC %u %s requested %.3f simulated %.3f\n", switches[k],
                   turning ? "yaw" : "forward", ref, actual);
        }
        s->pilot.ch[turning ? 0 : 2] = 0;
        advance(s, 180);
    }
    /* 前进与左转相抵，左前只剩小给定，持续不动也不应反复加力。 */
    const MecanumWheel_InitTypeDef *g = &s->motion.core.cfg.geometry;
    const float arm = .5f * (g->WheelbaseM + g->TrackWidthM);
    s->pilot.ch[2] = 660;
    s->pilot.ch[0] = 100 + (int)lroundf(.155f * 560 / (.40f * arm));
    s->stuck_wheel = 2;
    advance(s, 450);
    CHECK(s->motion.stage == YZ_DRIVE && s->motion.core.wheel_axis[1].resting);
    CHECK(!s->plant.current[1] && !s->motion.core.pi[1].PID.HasHistory);
    CHECK(fabsf(s->plant.rpm[0]) > 100 && fabsf(s->plant.rpm[2]) > 5);
    s->stuck_wheel = 0;
    s->pilot.ch[0] = 0;
    advance(s, 240);
    CHECK(!s->motion.core.wheel_axis[1].resting && s->plant.rpm[1] > 200);
    s->pilot.sc = YZ_UP;
    advance(s, 240);
    s->pilot.ch[2] = -660;
    advance(s, 500);
    CHECK(s->plant.speed.ForwardMps < -.45f);
    s->pilot.sa = false;
    advance(s, 3);
    CHECK(!s->motion.core.out.active);
    puts("PASS: SC driving and turning, live shifts, idle FL, reversal and SA stop");
}

static void independent(YzSim *s)
{
    s->pilot.sa = true; /* 上电时 SA 已上，必须重新下拨回中 */
    check_locked(s, 12);
    unlock(s);
    s->pilot.ch[2] = 660;
    advance(s, 750); /* 单次连续驾驶 3 秒 */
    CHECK(s->plant.speed.ForwardMps > .1f);
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) CHECK(s->motion.core.wheel_axis[i].active);
    s->mute_radio = true;
    for (unsigned i = 0; i < YZ_RADIO_TIMEOUT_MS/YZ_TICK_MS; ++i) CHECK(yz_sim_tick(s));
    CHECK(s->motion.reason == YZ_LINK);
    s->mute_radio = false;
    check_locked(s, 12);
    unlock(s);
    /* 仿真每三拍送一帧遥控数据，切换档位的第一拍须收到新帧。 */
    while (s->ticks % 3) advance(s, 1);
    s->pilot.sb = YZ_UP;
    advance(s, 12);
    CHECK(s->motion.stage == YZ_DRIVE && s->motion.mode == YZ_DOWN);
    CHECK(s->radio.sb_position == YZ_UP && !s->plant.current[0]);
    unlock(s);
    s->mute_wheel = 3;
    for (unsigned i = 0; i < 3; ++i) CHECK(yz_sim_tick(s));
    s->mute_wheel = 0;
    check_locked(s, 12);
    for (unsigned j = 0; j < 3; ++j) {
        unlock(s);
        YzFrame f = {.bus = 1, .dlc = 8, .id = 0x202, .data = {[6] = 30}};
        if (j == 0) f.data[6] = 55;
        if (j == 1) f.data[4] = 7;
        if (j == 2) {
            f.data[2] = (YZ_FAST_TRIP + 1) >> 8;
            f.data[3] = (YZ_FAST_TRIP + 1) & 255;
        }
        CHECK(yz_receive(&s->motion.core, &s->fb, &f, s->now));
        check_locked(s, 3); /* 同轮后续正常帧不能覆盖异常 */
        CHECK(s->fb.wheel_trip == 2);
    }
    for (unsigned j = 0; j < 8; ++j) {
        unlock(s);
        s->pilot.ch[2] = 660;
        advance(s, 75);
        CHECK(s->plant.speed.ForwardMps > .05f);
        s->pilot.sa = false;
        advance(s, 3);
        CHECK(!s->motion.core.out.active);
    }
    s->pilot.ch[2] = 0;
    puts("PASS: independent boot, 3 s hold, 8 re-arms, loss, wheel trips and no step output");
}
#endif

int main(void)
{
    YzConfig cfg;
    YzTuning t;
    YzSim s;
    CHECK(yz_drive_profile(&cfg, &t));
    measured(&cfg);
    track_orientation(&cfg);
    CHECK(yz_sim_init(&s, YZ_WHEELS, 0));
#if YZ_STANDALONE_WHEELS
    CHECK(cfg.wheel_current_only && cfg.groups == YZ_WHEELS && cfg.loops.enabled);
    CHECK(!t.wheel_power.budget_w && !yz_power_valid(&t.wheel_power));
    YzConfig bad = cfg;
    bad.wheel_current_only = false;
    CHECK(!yz_motion_init(&s.motion, &bad, &t));
    bad = cfg;
    bad.wheel_pi.CurrentLimit = 981;
    CHECK(!yz_motion_init(&s.motion, &bad, &t));
    bad = cfg;
    bad.loops.enabled = false;
    CHECK(!yz_motion_init(&s.motion, &bad, &t));
#else
    /* 整车目标仍使用主机提供的虚拟功率模型。 */
    cfg.groups = YZ_WHEELS;
    t.wheel_power = s.motion.tune.wheel_power;
#endif
    CHECK(yz_motion_init(&s.motion, &cfg, &t));
    CHECK(yz_bind(&s.devices, &cfg, &s.bus[0], &s.bus[1]));
#if YZ_STANDALONE_WHEELS
    speed_and_turns(&s);
    drive_recovery(&s);
    independent(&s);
#endif
    advance(&s, 12);
    s.pilot.sa = true;
    advance(&s, 12);
    for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
            for (int w = -1; w <= 1; ++w) mixed(&s, x, y, w);
    mixed(&s, -1, -1, -1);
    mixed(&s, 0, 0, 0);
    mixed(&s, 1, 0, 0);
    mixed(&s, -1, 0, 0);
    s.pilot.sa = false;
    advance(&s, 3);
    CHECK(s.motion.stage == YZ_LOCKED && !s.motion.core.out.active);
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) CHECK(!s.plant.current[i]);
    puts("PASS: 8 measured speed vectors, 27 stick combinations, reversal, neutral and SA off");
}
