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
            CHECK(fabsf(o->rotor_rpm[i]) <= 430.001f);
            CHECK(abs(s->plant.current[i]) <= 980 && s->plant.current[i] == o->current[i]);
        }
        if (s->motion.stage != YZ_DRIVE) continue;
        ChassisVelocity_TypeDef v = s->motion.body;
        CHECK(hypotf(v.ForwardMps, v.LeftMps) <= t->speed_mps + 1e-6f);
        CHECK(fabsf(v.YawRadps) <= t->yaw_radps + 1e-6f);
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

int main(void)
{
    YzConfig cfg;
    YzTuning t;
    YzSim s;
    CHECK(yz_drive_profile(&cfg, &t));
    measured(&cfg);
    /* 使用板端限幅和真实安装表，只在主机注入使能组和虚拟功率系数。 */
    CHECK(yz_sim_init(&s, YZ_WHEELS, 0));
    cfg.groups = YZ_WHEELS;
    t.wheel_power = s.motion.tune.wheel_power;
    CHECK(yz_motion_init(&s.motion, &cfg, &t));
    CHECK(yz_bind(&s.devices, &cfg, &s.bus[0], &s.bus[1]));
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
