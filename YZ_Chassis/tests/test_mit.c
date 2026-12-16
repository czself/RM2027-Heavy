/* MIT control and feedback checks run without opening any transport. */
#include "yz_plant.h"
#include "board/yz_profile.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr, "%s:%d failed: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)

static void profile(void)
{
    YzConfig field;
    YzChassis c;
    CHECK(yz_board_profile(&field));
    CHECK(field.dm.track_mode == DM_MODE_MIT && field.dm.leg_mode == DM_MODE_MIT);
    YzSim sim;
    CHECK(yz_sim_init(&sim, YZ_ALL, 0));
    const YzConfig cfg = sim.motion.core.cfg;
    for (unsigned i = 0; i < 2; ++i) {
        const YzDm *real[] = {&field.track[i], &field.leg[i].dm};
        const YzDm *fake[] = {&cfg.track[i], &cfg.leg[i].dm};
        for (unsigned j = 0; j < 2; ++j) {
            CHECK(real[j]->motor.bus == fake[j]->motor.bus && fake[j]->motor.bus == 1);
            CHECK(real[j]->motor.id == fake[j]->motor.id && real[j]->master_id == 0);
            CHECK(real[j]->range.PositionMaxRad == fake[j]->range.PositionMaxRad);
            CHECK(real[j]->range.VelocityMaxRadps == fake[j]->range.VelocityMaxRadps);
            CHECK(real[j]->range.TorqueMaxNm == fake[j]->range.TorqueMaxNm);
        }
    }
    CHECK(yz_init(&c, &cfg) == YZ_NEED_STOP);
    YzConfig bad;
#define BAD(field, value) do { bad = cfg; bad.field = (value); \
    CHECK(yz_init(&c, &bad) == YZ_INVALID_CONFIG); } while (0)
    BAD(dm.serial_master_zero, false);
    BAD(track[1].master_id, 0x201);
    BAD(leg[0].dm.motor.id, 5);
    BAD(dm.track_mode, DM_MODE_VELOCITY);
    BAD(dm.leg_mode, DM_MODE_DEFAULT);
    BAD(dm.track_kd, 0.0001f);
    BAD(dm.track_kd, 5.01f);
    BAD(dm.leg_kp, 0.01f);
    BAD(dm.leg_kp, 501);
    BAD(dm.leg_kd, 0);
    BAD(dm.leg_kd, NAN);
    BAD(dm.leg_kd, INFINITY);
    BAD(max_track_radps, 0.001f);
    BAD(leg[1].min_rad, cfg.leg[1].max_rad - .0001f);
#undef BAD
    YzConfig unique = cfg;
    unique.dm.serial_master_zero = false;
    for (unsigned i = 0; i < 2; ++i) {
        unique.track[i].master_id = 0x31 + i;
        unique.leg[i].dm.master_id = 0x33 + i;
    }
    CHECK(yz_init(&c, &unique) == YZ_NEED_STOP);
    unique.track[1].master_id = 7; /* collision with left leg MIT command */
    CHECK(yz_init(&c, &unique) == YZ_INVALID_CONFIG);
}

static void demux(void)
{
    YzSim sim;
    YzConfig field;
    CHECK(yz_sim_init(&sim, YZ_ALL, 0) && yz_board_profile(&field));
    YzChassis *c = &sim.motion.core;
    YzFeedback fb = {0};
    YzSample *slots[] = {&fb.track[0], &fb.track[1], &fb.leg[0], &fb.leg[1]};
    YzFrame f = {.bus = 1, .dlc = 8, .id = 0,
                 .data = {0, 0xff, 0xff, 0, 0x0f, 0xff, 20, 21}};
    const unsigned order[] = {3, 0, 2, 1, 0, 3};
    for (unsigned i = 0; i < sizeof order / sizeof *order; ++i) {
        unsigned k = order[i];
        f.data[0] = 0x15 + k;
        CHECK(yz_observed_dm(&field, &f) == k + 5);
        CHECK(yz_receive(c, &fb, &f, 20 + i));
        for (unsigned j = 0; j < 4; ++j)
            CHECK((slots[j]->stamp_ms == 20 + i) == (j == k));
        CHECK(slots[k]->position_rad == 12.5f && slots[k]->speed == (k < 2 ? -30 : -10));
        CHECK(slots[k]->torque_nm == (k < 2 ? 10 : 28));
    }
    const YzFeedback saved = fb;
    f.data[0] = 0x19;
    CHECK(!yz_observed_dm(&field, &f) && !yz_receive(c, &fb, &f, 80));
    f.data[0] = 0x18;
    f.bus = 2;
    CHECK(!yz_observed_dm(&field, &f) && !yz_receive(c, &fb, &f, 81));
    f.bus = 1;
    f.dlc = 7;
    CHECK(!yz_observed_dm(&field, &f) && !yz_receive(c, &fb, &f, 82));
    CHECK(!memcmp(&saved, &fb, sizeof fb));
}

static void endpoints(void)
{
    YzSim sim;
    CHECK(yz_sim_init(&sim, YZ_ALL, 0));
    YzChassis *c = &sim.motion.core;
    c->state = YZ_RUNNING;
    c->out.active = YZ_ALL;
    YzPreview plan;
    for (unsigned high = 0; high < 2; ++high) {
        for (unsigned i = 0; i < 2; ++i) {
            const YzLeg *l = &c->cfg.leg[i];
            c->out.leg_rad[i] = l->zero_rad + l->dm.motor.sign * (high ? l->max_rad : l->min_rad);
            c->out.track_radps[i] = (i ? 1 : -1) * c->cfg.max_track_radps;
        }
        CHECK(yz_preview(&plan, &sim.devices, c) && plan.count == 5 && plan.serial_master_zero);
        const unsigned ids[] = {0x200, 5, 7, 6, 8};
        for (unsigned j = 0; j < 5; ++j)
            CHECK(plan.frame[j].bus == 1 && plan.frame[j].dlc == 8 && plan.frame[j].id == ids[j]);
        for (unsigned i = 0; i < 2; ++i) {
            const YzLeg *l = &c->cfg.leg[i];
            const uint8_t *b = plan.frame[2 + 2*i].data;
            const double x = (256*b[0] + b[1]) * 25.0 / 65535.0 - 12.5;
            const double q = l->dm.motor.sign * (x - l->zero_rad);
            CHECK(q >= l->min_rad && q <= l->max_rad);
            CHECK(fabs(x - c->out.leg_rad[i]) <= 50.0 / 65535.0);
            CHECK(16*b[2] + (b[3] >> 4) == 2047 && (b[6] & 15) == 7 && b[7] == 255);
            CHECK((b[3] & 15)*256 + b[4] == 982 && 16*b[5] + (b[6] >> 4) == 982);
            b = plan.frame[1 + 2*i].data;
            const double v = (16*b[2] + (b[3] >> 4)) * 60.0 / 4095.0 - 30;
            CHECK(fabs(v) <= 9 && fabs(v - c->out.track_radps[i]) <= 60.0 / 4095);
            CHECK((b[3] & 15) == 0 && !b[4] && 16*b[5] + (b[6] >> 4) == 1638);
        }
    }
    /* Keep the original Kd=1.5 encoding fixture independent of simulation tuning. */
    c->cfg.dm.track_kd = 1.5f;
    CHECK(yz_preview(&plan, &sim.devices, c));
    for (unsigned i = 0; i < 2; ++i) {
        const uint8_t *b = plan.frame[1 + 2*i].data;
        CHECK(16*b[5] + (b[6] >> 4) == 1228);
    }
    float saved = c->out.leg_rad[1];
    c->out.leg_rad[1] = NAN;
    CHECK(!yz_preview(&plan, &sim.devices, c) && !plan.count);
    c->out.leg_rad[1] = saved - 0.01f; /* right leg reversed */
    CHECK(!yz_preview(&plan, &sim.devices, c) && !plan.count);
    c->out.leg_rad[1] = saved;
    sim.devices.leg[1].CommandID = 0x108;
    CHECK(!yz_preview(&plan, &sim.devices, c) && !plan.count);
    c->state = YZ_ESTOP;
    CHECK(!yz_motion_frames(&plan, &sim.devices, &sim.motion) && !plan.count);
}

static void neutral(void)
{
    YzSim s;
    CHECK(yz_sim_init(&s, YZ_ALL, 0));
    for (unsigned n = 0; n < 100; ++n) {
        s.pilot.sa = n >= 6;
        CHECK(yz_sim_tick(&s));
    }
    CHECK(s.motion.stage == YZ_DRIVE);
    const float q0 = s.plant.q[0], q1 = s.plant.q[1];
    double travel[2] = {0};
    for (unsigned n = 0; n < 2500; ++n) {
        CHECK(yz_sim_tick(&s) && s.motion.stage == YZ_DRIVE);
        YzPreview copy;
        CHECK(yz_preview(&copy, &s.devices, &s.motion.core));
        for (unsigned i = 0; i < 2; ++i) {
            const unsigned slot = 1 + 2*i;
            CHECK(!memcmp(copy.frame[slot].data, s.frames.frame[slot].data, 8));
            CHECK(fabsf(s.plant.pulley[i]) < 0.001f);
            travel[i] += s.plant.pulley[i] * (YZ_TICK_MS * .001);
        }
    }
    CHECK(fabs(travel[0]) < 1e-5 && fabs(travel[1]) < 1e-5);
    CHECK(fabsf(s.plant.q[0] - q0) < .0001f && fabsf(s.plant.q[1] - q1) < .0001f);
    printf("MIT 10s hold: pulley travel %.8f / %.8f rad\n", travel[0], travel[1]);
}

int main(void)
{
    profile();
    demux();
    endpoints();
    neutral();
    printf("MIT frames: %u checks passed\n", checks);
    return 0;
}
