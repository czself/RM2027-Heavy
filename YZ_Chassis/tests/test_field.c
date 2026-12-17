#include "yz_plant.h"
#include "board/yz_profile.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "field_samples.h"

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))
#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expr); exit(1); } } while (0)

/* 现场两次独立操作。左杆前后左右、右杆左右前后、两次左前斜推。 */
static void directions(void)
{
    const int expect[][4] = {
        {1,0,0,0}, {-1,0,0,0}, {0,1,0,0}, {0,-1,0,0},
        {0,0,1,0}, {0,0,-1,0}, {0,0,0,1}, {0,0,0,-1},
        {1,1,0,0}, {0,0,1,1}
    };
    CHECK(COUNT(expect) == COUNT(sticks));
    for (unsigned i = 0; i < COUNT(sticks); ++i) {
        YzRadio r = {0};
        CHECK(yz_radio_feed(&r, sticks[i], ET08_FRAME_BYTES, 1));
        CHECK(!r.enabled && !r.proceed && r.mode == YZ_DOWN && r.height == YZ_DOWN);
        CHECK(r.forward == expect[i][0] && r.left == expect[i][1]);
        CHECK(r.yaw == expect[i][2] && r.extend == expect[i][3]);
    }
}

static void toggle_sa(unsigned phase)
{
    YzSim s;
    CHECK(yz_sim_init(&s, YZ_WHEELS, 0));
    s.mute_radio = true;
    const uint32_t base = toggle[0].ms[0] - YZ_TICK_MS + phase;
    for (unsigned n = 0; n < COUNT(toggle); ++n) {
        const Run *run = &toggle[n];
        for (unsigned j = 0; j < run->count; ++j) {
            const uint32_t t = run->ms[j] - base;
            while (s.now + YZ_TICK_MS < t) CHECK(yz_sim_tick(&s));
            yz_radio_feed(&s.radio, run->bytes, ET08_FRAME_BYTES, t);
            CHECK(yz_sim_tick(&s));
            if (n < 2 || n == 4) CHECK(s.motion.stage == YZ_READY);
            if (n == 1) CHECK(!s.radio.enabled && s.radio.stamp_ms + base == 475925);
            if (n == 2 && j) CHECK(s.motion.stage == YZ_DRIVE);
            if (n == 3) CHECK(!s.motion.core.out.active && s.motion.stage == YZ_FAULT);
            for (unsigned i = 0; i < WHEEL_COUNT; ++i) CHECK(!s.plant.current[i]);
        }
    }
}

static void toggle_sd(const Run *trace, size_t count, YzSwitch height)
{
    YzRadio r = {0};
    for (size_t n = 0; n < count; ++n) {
        const Run *run = &trace[n];
        for (size_t j = 0; j < run->count; ++j) {
            const bool mid = n % 2;
            const uint32_t previous = r.stamp_ms;
            CHECK(yz_radio_feed(&r, run->bytes, ET08_FRAME_BYTES, run->ms[j]) == !mid);
            CHECK(r.valid && !r.enabled && r.height == height && !r.breaks);
            CHECK(r.sd_transition == mid);
            if (mid) CHECK(!r.proceed && r.stamp_ms == previous && !yz_radio_neutral(&r));
            else CHECK(r.proceed == (run->bytes == sd_1493 || run->bytes == sd_1694 ||
                                     run->bytes == sd_1896));
        }
    }
}

static void reject_unknown(void)
{
    YzRadio r = {0};
    CHECK(!yz_radio_feed(&r, sa_mid, 25, 0) && !r.valid);
    CHECK(yz_radio_feed(&r, rest, 25, 10));
    CHECK(!yz_radio_feed(&r, sa_mid, 25, 109) && r.valid && !r.enabled);
    CHECK(!yz_radio_feed(&r, sa_mid, 25, 110) && !r.valid);
    CHECK(yz_radio_feed(&r, rest, 25, 120));
    CHECK(!yz_radio_feed(&r, sd_1024, 25, 135) && !r.valid); /* SC 不匹配 */
    uint8_t moving[25];
    memcpy(moving, sa_mid, sizeof moving);
    moving[1] = 0xff; /* 右摇杆离开死区 */
    CHECK(yz_radio_feed(&r, rest, 25, 150));
    CHECK(!yz_radio_feed(&r, moving, 25, 165) && !r.valid);
}

/* 原始关机段中 SA 下位。先按原样验证链路，再用完全相同的时序和标志
 * 叠加仿真 SA 上位、左杆前推，覆盖两次丢帧以及中间短暂恢复。 */
static void original_loss(void)
{
    YzRadio r = {0};
    for (size_t n = 0; n < COUNT(shutdown); ++n) {
        const Run *run = &shutdown[n];
        for (size_t j = 0; j < run->count; ++j) {
            CHECK(yz_radio_feed(&r, run->bytes, 25, run->ms[j]) == (run->bytes == rest));
            CHECK(!r.enabled && r.valid == (run->bytes != failsafe));
        }
        if (n == 1) CHECK(r.stamp_ms == 637539 && r.lost == 13);
    }
    CHECK(r.stamp_ms == 637942 && r.good == 23 && r.lost == 88);
    CHECK(shutdown[4].ms[0] - r.stamp_ms == 1024);
}

static unsigned moving_loss(unsigned first, unsigned phase)
{
    YzSim s;
    CHECK(yz_sim_init(&s, YZ_WHEELS, 0));
    while (s.now < 24) CHECK(yz_sim_tick(&s));
    s.pilot.sa = true;
    while (s.now < 48) CHECK(yz_sim_tick(&s));
    s.pilot.ch[2] = 670;
    while (s.now < 400) CHECK(yz_sim_tick(&s));
    CHECK(s.motion.stage == YZ_DRIVE && s.plant.speed.ForwardMps > 0);
    s.mute_radio = true;
    const uint32_t base = shutdown[first].ms[0] - s.now - YZ_TICK_MS + phase;
    const uint32_t last = (first ? 637942u : 637539u) - base;
    unsigned delay = 0;
    for (unsigned n = first; n < COUNT(shutdown); ++n) {
        const Run *run = &shutdown[n];
        uint8_t packet[25];
        memcpy(packet, run->bytes, sizeof packet);
        if (run->bytes != failsafe) {
            memcpy(packet + 1, sticks[0] + 1, 5); /* CH3 +670，其余轴不变 */
            packet[6] = sa_high[6];
            packet[7] = sa_high[7];
        }
        for (size_t j = 0; j < run->count; ++j) {
            const uint32_t t = run->ms[j] - base;
            while (s.now < t) {
                if (s.now + YZ_TICK_MS >= t) yz_radio_feed(&s.radio, packet, sizeof packet, t);
                CHECK(yz_sim_tick(&s));
                if (s.now < last + YZ_RADIO_TIMEOUT_MS) {
                    CHECK(s.motion.stage == YZ_DRIVE && s.motion.core.out.active);
                } else {
                    if (!delay) delay = s.now - last;
                    CHECK(s.motion.stage == YZ_FAULT && s.motion.reason == YZ_LINK);
                    CHECK(!s.motion.core.out.active);
                    for (unsigned i = 0; i < WHEEL_COUNT; ++i) CHECK(!s.plant.current[i]);
                }
            }
        }
    }
    CHECK(delay >= 100 && delay <= 103);
    return delay;
}

/* CAN1 静态监听 watch24 的末帧。时间与 SA 状态为主机注入，未向实车发帧。 */
static void wheel_subsets(uint8_t groups)
{
    const YzFrame frames[] = {
        { .bus=1, .dlc=8, .id=0x201, .data={0x12,0x5c,0,0,0xff,0xf7,0x15,0} },
        { .bus=1, .dlc=8, .id=0x202, .data={0x05,0x2b,0,0,0,0x09,0x14,0} },
        { .bus=1, .dlc=8, .id=0x203, .data={0x0d,0xc3,0,0,0xff,0xc1,0x14,0} },
        { .bus=1, .dlc=8, .id=0x204, .data={0x0c,0x37,0,0,0,0x02,0x14,0} }
    };
    for (unsigned mask = 0; mask < 16; ++mask) {
        YzSim s;
        CHECK(yz_sim_init(&s, groups, 0));
        for (uint32_t t = 4; t <= 32; t += YZ_TICK_MS) {
            if (t == 4 || t == 20) CHECK(yz_radio_feed(&s.radio, t == 4 ? rest : sa_high, 25, t));
            for (unsigned i = 0; i < COUNT(frames); ++i) {
                if (!(mask & (1u << i))) continue;
                CHECK(yz_receive(&s.motion.core, &s.fb, &frames[i], t));
                CHECK(s.fb.wheel[i].valid && s.fb.wheel[i].speed == 0);
            }
            yz_motion_tick(&s.motion, t, &s.radio, &s.fb);
            CHECK(yz_motion_frames(&s.frames, &s.devices, &s.motion));
            if (mask != 15) {
                CHECK(!s.motion.core.out.active);
                for (unsigned i = 1; i < s.frames.count; ++i)
                    CHECK(s.frames.frame[i].data[7] == 0xfd);
            }
        }
        if (mask == 15) CHECK(s.motion.stage == (groups == YZ_ALL ? YZ_STARTING : YZ_DRIVE));
        else CHECK(s.motion.stage == YZ_FAULT && s.motion.reason == YZ_WHEELS_MISSING &&
                   s.motion.missing_wheels == (mask ^ 15u));
    }
}

/* 每只轮分别前转，时间窗 297262..330044 ms。用累计编码器增量检查板上表，
 * 不借用仿真的安装符号。速度正负由该轮 |rpm| > 15 的有效样本数交叉确认。 */
static void passive_direction(void)
{
    static const int32_t counts[] = {-73815, 84865, 71292, -91281};
    static const unsigned positive[] = {9, 3209, 3297, 7};
    static const unsigned negative[] = {3403, 45, 50, 3985};
    YzConfig cfg;
    CHECK(yz_board_profile(&cfg));
    YzFeedback fb = {0};
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        int sign = counts[i] > 0 ? 1 : -1;
        CHECK(cfg.wheel[i].bus == 1 && cfg.wheel[i].id == i + 1);
        CHECK(cfg.wheel[i].sign == sign && (positive[i] > negative[i]) == (sign > 0));
        fb.wheel[i] = (YzSample){.valid = true, .speed = sign * 100.0f};
    }
    /* 仅为合成等速向量。原始四段读数并不同步。 */
    ChassisVelocity_TypeDef v;
    CHECK(yz_measure_wheels(&cfg, &fb, &v));
    CHECK(v.ForwardMps > 0 && !v.LeftMps && !v.YawRadps);
}

/* 两侧从收回到工装固定的下伸姿态。每个姿态每侧 32 帧位置码相同。
 * 此处只检查方向，两个姿态均不能当作限位。 */
static void passive_leg_direction(void)
{
    const int retracted[YZ_SIDES] = {33987, 30070};
    const int extended[YZ_SIDES] = {37505, 26516};
    YzConfig cfg;
    CHECK(yz_board_profile(&cfg));
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        const YzMotor motor = cfg.leg[i].dm.motor;
        CHECK(motor.bus == 1 && motor.id == 7 + i);
        CHECK(motor.sign == (extended[i] > retracted[i] ? -1 : 1));
        CHECK(motor.sign * (extended[i] - retracted[i]) < 0);
    }
}

int main(void)
{
    directions();
    toggle_sd(sd_low, COUNT(sd_low), YZ_DOWN);
    toggle_sd(sd_mid, COUNT(sd_mid), YZ_MIDDLE);
    toggle_sd(sd_high, COUNT(sd_high), YZ_UP);
    reject_unknown();
    original_loss();
    for (unsigned p = 0; p < YZ_TICK_MS; ++p) {
        toggle_sa(p);
        unsigned first = moving_loss(0, p), second = moving_loss(2, p);
        printf("phase %u: loss #1 %u ms, #2 %u ms, no automatic restart\n", p, first, second);
    }
    wheel_subsets(YZ_WHEELS);
    wheel_subsets(YZ_ALL);
    passive_direction();
    passive_leg_direction();
    puts("field replay: 10 stick samples, SA, SD at 3 heights, shutdown, 2 x 16 wheel sets");
    return 0;
}
