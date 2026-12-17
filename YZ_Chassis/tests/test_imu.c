#include "board/drive/yz_settings.h"
#include "yz_plant.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)

static void push(YzImu *a, YzImuSample *s, bool zero, float wheel)
{
    s->stamp_ms += 4;
    yz_imu_feed(a, s, s->stamp_ms, zero, wheel);
}

static void sensor(void)
{
    YzImu a = {0};
    /* 倒装，毫秒时间戳跨 UINT32_MAX，全程带 0.01 rad/s 偏置。 */
    YzImuSample s = {.accel_g = {0, 0, -1}, .gyro_radps = {0, 0, .01f},
                     .stamp_ms = UINT32_MAX - 1600};
    for (int n = 0; n < 350; ++n) push(&a, &s, false, 0);
    CHECK(!a.calibrated);
    for (int n = 0; n < 280; ++n) push(&a, &s, true, 0);
    s.gyro_radps.x = .12f;
    push(&a, &s, true, 0);
    CHECK(!a.calibrated && !a.zero_count);
    s.gyro_radps.x = 0;
    for (int n = 0; n < 330; ++n) push(&a, &s, true, NAN);
    CHECK(a.usable && a.calibrated && fabsf(a.bias.z - .01f) < .00001f);
    CHECK(fabsf(a.up.z + 1) < 1e-5f);
    s.gyro_radps.z = -.49f;
    for (int n = 0; n < 2000; ++n) push(&a, &s, false, .50f);
    CHECK(fabsf(a.heading_rad - (4 - 6.283185f)) < .001f);
    CHECK(fabsf(a.fused_radps - .50f) < .001f && a.wheel_weight > .10f);
    push(&a, &s, false, .25f);
    CHECK(a.wheel_weight == 0 && a.usable);
    push(&a, &s, false, -.30f);
    CHECK(!a.usable && a.conflicts && a.mode == YZ_IMU_DEGRADED);
    for (int n = 0; n < 24; ++n) push(&a, &s, false, .5f);
    CHECK(a.usable && a.recoveries);
    yz_imu_feed(&a, &s, s.stamp_ms, false, 0); /* 重复帧 */
    CHECK(!a.usable);
    for (int n = 0; n < 24; ++n) push(&a, &s, false, .5f);
    CHECK(a.usable);
    CHECK(yz_imu_yaw(&a, s.stamp_ms+9, .004f, .1f, .4f, 0, false, true, false) == .1f);
    CHECK(!a.usable && !a.integral && !a.trim_radps);
    s.accel_g.z = NAN;
    push(&a, &s, false, 0);
    CHECK(!a.usable && isfinite(a.heading_rad));
    s.accel_g.z = -1;
    s.gyro_radps.z = INFINITY;
    push(&a, &s, false, 0);
    CHECK(!a.usable && isfinite(a.heading_rad));
    /* 跨越 ±π 的平移纠偏只走短边。 */
    s.gyro_radps.z = .01f;
    for (int n = 0; n < 30; ++n) push(&a, &s, false, 0);
    a.heading_rad = 3.140f;
    yz_imu_yaw(&a, s.stamp_ms, .004f, 0, .40f, .15f, true, false, false);
    a.heading_rad = -3.140f;
    float trim = yz_imu_yaw(&a, s.stamp_ms, .004f, 0, .4f, .15f, true, false, false);
    CHECK(trim < 0 && trim >= -.004f);
    /* 静止朝向为 -Z，后来相对倾斜约 30°，保留估计而退出平地修正。 */
    s.accel_g = (YzVec3){.50f, 0, -.8660254f};
    for (int n = 0; n < 1000; ++n) push(&a, &s, false, 0);
    CHECK(!a.usable && !a.trim_radps && fabsf(a.tilt_rad - .5236f) < .01f);
    float pitch, roll;
    CHECK(!yz_imu_angles(&a, (YzVec3){0}, &pitch, &roll));
    CHECK(!yz_imu_angles(&a, (YzVec3){0,0,1}, &pitch, &roll));
    CHECK(yz_imu_angles(&a, (YzVec3){1,0,0}, &pitch, &roll));
    CHECK(fabsf(pitch - .5236f) < .01f && fabsf(roll) < .001f);
    CHECK(yz_imu_angles(&a, (YzVec3){0,1,0}, &pitch, &roll));
    CHECK(fabsf(roll - .5236f) < .01f && fabsf(pitch) < .001f);
    puts("PASS zeroing, inverted mount, timestamp wrap, yaw wrap, tilt, disagreement and stale samples");
}

static void advance(YzSim *s, int ticks)
{
    for (int i = 0; i < ticks; ++i) {
        CHECK(yz_sim_tick(s));
        CHECK(s->motion.stage != YZ_FAULT);
        CHECK(s->frames.count == 1 && s->frames.frame[0].bus == 1);
        CHECK(s->frames.frame[0].id == 0x200 && s->frames.frame[0].dlc == 8);
        CHECK(fabsf(s->motion.imu.trim_radps) <= .18001f);
        for (int j = 0; j < 4; ++j) CHECK(abs(s->plant.current[j]) <= YZ_CURRENT_MAX);
    }
}

static void start(YzSim *s, bool online)
{
    YzConfig cfg;
    YzTuning t;
    CHECK(yz_drive_profile(&cfg, &t));
    CHECK(yz_sim_init(s, YZ_WHEELS, 0));
    CHECK(yz_motion_init(&s->motion, &cfg, &t));
    CHECK(yz_bind(&s->devices, &cfg, &s->bus[0], &s->bus[1]));
    s->gyro_bias_radps = .012f;
    s->imu_present = online;
    advance(s, 345);
    CHECK(s->motion.stage == YZ_READY && s->motion.imu.usable == online);
    s->pilot.sa = true;
    advance(s, 12);
    CHECK(s->motion.stage == YZ_DRIVE);
}

static float translate(bool imu, bool side, YzSwitch gear)
{
    YzSim s;
    start(&s, imu);
    s.pilot.sc = gear;
    s.pilot.ch[side ? 3 : 2] = 480;
    advance(&s, 200);
    const float initial = s.plant.yaw;
    s.yaw_disturbance_radps = side ? -.08f : .08f;
    advance(&s, 750);
    const float error = fabsf(s.plant.yaw - initial);
    CHECK(s.motion.imu.usable == imu);
    if (imu) CHECK(s.motion.imu.mode == YZ_IMU_HOLD && s.motion.imu.trim_radps * s.yaw_disturbance_radps < 0);
    s.pilot.ch[2] = s.pilot.ch[3] = 0;
    advance(&s, 190);
    CHECK(!s.motion.imu.trim_radps && !s.motion.imu.integral);
    for (unsigned i = 0; i < 4; ++i) CHECK(!s.plant.current[i]);
    return 57.29578f * error;
}

static float turn(bool imu, int sign)
{
    YzSim s;
    start(&s, imu);
    s.pilot.ch[0] = sign * 380; /* 低档半杆，给定 ±0.20 rad/s */
    s.yaw_disturbance_radps = -.07f * sign;
    advance(&s, 1000);
    CHECK(s.motion.imu.usable == imu);
    CHECK(sign * s.plant.speed.YawRadps > .08f);
    if (imu) CHECK(s.motion.imu.mode == YZ_IMU_TURN && sign * s.motion.imu.trim_radps > 0);
    const float error = fabsf(s.plant.speed.YawRadps - .20f * sign);
    /* 转向结束后继续平移，不能追回转向前的角度。 */
    s.pilot.ch[0] = 0;
    s.pilot.ch[2] = 440;
    s.yaw_disturbance_radps = 0;
    advance(&s, 120);
    if (imu) CHECK(s.motion.imu.mode == YZ_IMU_HOLD &&
                   fabsf(s.motion.imu.reference_rad - s.motion.imu.heading_rad) < .03f);
    return error;
}

static void changing_load(void)
{
    YzSim s;
    start(&s, true);
    s.pilot.ch[2] = 520;
    s.pilot.sc = YZ_MIDDLE;
    advance(&s, 180);
    float peak = 0;
    for (int k = 0; k < 4000; ++k) {
        /* 四秒一段，偏转从一侧换到另一侧，最后撤去。加入缓变零偏和抖动。 */
        s.yaw_disturbance_radps = k < 1000 ? .07f : k < 2000 ? -.07f : k < 3000 ? .04f : 0;
        s.gyro_bias_radps = .012f + .001f*sinf(.001f*k) + .003f*sinf(.87f*k);
        advance(&s, 1);
        CHECK(s.motion.imu.mode == YZ_IMU_HOLD && s.motion.imu.usable);
        peak = fmaxf(peak, fabsf(s.plant.yaw));
    }
    printf("16 s alternating disturbance + gyro drift: peak %.4f deg, final %.4f deg\n",
           57.29578f * peak, 57.29578f * fabsf(s.plant.yaw));
    CHECK(peak < .070f && fabsf(s.plant.yaw) < .04f);
}

static void fallback(void)
{
    YzSim s;
    start(&s, true);
    s.pilot.ch[2] = 520;
    s.yaw_disturbance_radps = .08f;
    advance(&s, 250);
    CHECK(s.motion.imu.trim_radps < -.03f);
    s.imu_dropout = true;
    advance(&s, 1);
    CHECK(!s.motion.imu.trim_radps && !s.motion.imu.usable);
    advance(&s, 60);
    CHECK(s.plant.speed.ForwardMps > .08f && s.motion.stage == YZ_DRIVE);
    s.imu_dropout = false;
    advance(&s, 19);
    CHECK(!s.motion.imu.usable);
    advance(&s, 1);
    CHECK(s.motion.imu.usable && fabsf(s.motion.imu.trim_radps) < .005f);
    s.pilot.sc = s.pilot.sb = YZ_UP;
    advance(&s, 250);
    CHECK(s.plant.speed.ForwardMps > .36f && s.motion.imu.mode == YZ_IMU_HOLD);
    s.pilot.ch[2] = 0;
    s.pilot.ch[0] = -390;
    advance(&s, 200);
    CHECK(s.motion.imu.mode == YZ_IMU_TURN);
    s.pilot.sa = false;
    advance(&s, 5);
    CHECK(!s.motion.core.out.active && !s.motion.imu.trim_radps && !s.motion.imu.integral);
    start(&s, true);
    s.pilot.ch[0] = 380;
    advance(&s, 200);
    s.mute_radio = true;
    for (int i = 0; i < 30; ++i) CHECK(yz_sim_tick(&s));
    CHECK(s.motion.stage == YZ_FAULT && s.motion.reason == YZ_LINK &&
          !s.motion.core.out.active && !s.motion.imu.trim_radps && !s.motion.imu.integral);
    start(&s, true);
    s.pilot.ch[2] = 500;
    advance(&s, 150);
    s.mute_wheel = 3;
    for (int i = 0; i < 12; ++i) CHECK(yz_sim_tick(&s));
    CHECK(s.motion.stage == YZ_FAULT && !s.motion.core.out.active && !s.motion.imu.trim_radps);
    puts("PASS dropout, 20-sample rejoin, SC/SB, SA down, RC loss, wheel-only CAN and current bound");
}

int main(void)
{
    sensor();
    for (int i = YZ_DOWN; i >= YZ_UP; --i)
        for (int side = 0; side < 2; ++side) {
            const float off = translate(false, side, (YzSwitch)i);
            const float on = translate(true, side, (YzSwitch)i);
            printf("SC=%d %s yaw error (deg) after 3 s: off %.4f on %.4f\n",
                   i, side ? "strafe" : "forward", off, on);
            CHECK(off > 12 && on < 1 && on < .1f * off);
        }
    for (int i = -1; i <= 1; i += 2) {
        const float off = turn(false, i), on = turn(true, i);
        printf("yaw sign=%d rate error (rad/s) after 4 s: off %.5f on %.5f\n", i, off, on);
        CHECK(off > .05f && on < .025f && on < .35f * off);
    }
    changing_load();
    fallback();
}
