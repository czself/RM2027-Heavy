/* Negative controls only. These simulated confirmations deliberately ignore the terrain. */
#include "yz_plant.h"
#include <stdio.h>
#include <stdlib.h>

static int same(const YzSample *a, const YzSample *b)
{
    return a->valid == b->valid && a->fault == b->fault && a->stamp_ms == b->stamp_ms &&
           a->dm_status == b->dm_status && a->speed == b->speed &&
           a->position_rad == b->position_rad && a->torque_nm == b->torque_nm;
}

static void scenario(int rear)
{
    YzSim s, reference;
    if (!yz_sim_init(&s, YZ_ALL, .2f)) exit(2);
    if (!yz_sim_init(&reference, YZ_ALL, .2f)) exit(2);
    s.pilot.sb = s.pilot.sc = YZ_UP;
    unsigned dwell = 0;
    while (s.now < 16000) {
        const YzStage before = s.motion.stage;
        s.pilot.sa = s.now >= 120;
        s.pilot.sd = s.now >= 300;
        if (!rear && before == YZ_CROSS) s.wheel_grip = .90f;
        if (rear && before == YZ_EXIT) s.wheel_grip = .10f;
        if (before == YZ_CONFIRM || before == YZ_VERIFY) {
            dwell += YZ_TICK_MS;
            if (dwell > 100 && dwell < 500) s.pilot.sd = false;
            if (before == YZ_CONFIRM && rear && !yz_sim_support(&s.plant)) exit(3);
        } else dwell = 0;
        reference.pilot = s.pilot;
        if (!yz_sim_tick(&s) || !yz_sim_tick(&reference)) exit(4);
        for (unsigned i = 0; i < WHEEL_COUNT; ++i)
            if (!same(&s.fb.wheel[i], &reference.fb.wheel[i])) exit(5);
        for (unsigned i = 0; i < 2; ++i)
            if (!same(&s.fb.track[i], &reference.fb.track[i]) ||
                !same(&s.fb.leg[i], &reference.fb.leg[i])) exit(6);
        if (s.motion.stage != reference.motion.stage) exit(7);
        if (s.motion.stage == YZ_FAULT) break;
        if ((rear && s.motion.stage == YZ_DONE) || (!rear && s.motion.stage == YZ_RETRACT)) {
            if (rear ? !reference.plant.crossed : !yz_sim_support(&reference.plant)) exit(8);
            printf("%u ticks of identical 8-motor feedback. Reference guide %.2f mm, rear %.2f mm.\n",
                   s.ticks, reference.plant.guide_x * 1000, reference.plant.rear_x * 1000);
            printf("deliberate false confirmation: %s -> %s, guide %.2f mm, rear %.2f mm, guide_support=%d, rear_crossed=%d\n",
                   yz_stage_name(before), yz_stage_name(s.motion.stage), 1000*s.plant.guide_x,
                   1000*s.plant.rear_x, yz_sim_support(&s.plant), s.plant.crossed);
            return;
        }
    }
    printf("remained in %s, reason=%d\n", yz_stage_name(s.motion.stage), s.motion.reason);
}

int main(void)
{
    scenario(0);
    scenario(1);
    return 0;
}
