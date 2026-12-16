/* Offline only. Each trial starts with a fresh controller and virtual chassis.
 * Sample the baseline at radio update times so every pause actually takes effect.
 * The virtual operator observes the simulated terrain. The controller cannot. */
#include "yz_plant.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned times[2000], nt;
static bool cascade;

static void trial(const char *set, int mm, int sc, float kd, float load,
                  float cross, float exitgrip, unsigned pause)
{
    YzSim s;
    if (!(cascade ? yz_sim_cascade : yz_sim_init)(&s, YZ_ALL, mm / 1000.0f)) exit(1);
    YzConfig cfg = s.motion.core.cfg;
    cfg.dm.track_kd = kd;
    if (!yz_motion_init(&s.motion, &cfg, &s.motion.tune)) exit(1);
    s.resistance_nm = load;
    s.pilot.sb = YZ_UP;
    s.pilot.sc = (YzSwitch)((200 - sc) / 50);

    int wait = 0;
    float gx = NAN, rx = NAN, gap = NAN, torque = NAN, vel = NAN;
    bool supported = false, rear = false;
    const char *last = "none", *pausephase = "-";
    while (s.now < 18000) {
        const YzStage y = s.motion.stage;
        if (y == YZ_DONE || y == YZ_FAULT) break;
        last = yz_stage_name(y);
        s.pilot.sa = s.now >= 120;
        s.pilot.sd = s.now >= 300;
        if (pause && s.now == pause) pausephase = last;
        if (!strcmp(set, "base") && s.ticks % 3 == 0 &&
            y >= YZ_SEEK && y <= YZ_LEVEL && y != YZ_CONFIRM) {
            if (nt >= 2000) exit(3);
            times[nt++] = s.now;
        }
        if (pause && s.now >= pause && s.now < pause + 480) s.pilot.sd = false;
        if (y == YZ_CROSS) s.wheel_grip = cross;
        if (y == YZ_EXIT) s.wheel_grip = exitgrip;
        if (y == YZ_LIFT && s.motion.stage_ms == 128) {
            vel = fabsf(s.fb.track[0].speed);
            torque = fabsf(s.fb.track[0].torque_nm);
        }
        if (y == YZ_CONFIRM || y == YZ_VERIFY) {
            wait += YZ_TICK_MS;
            if (wait > 100) s.pilot.sd = false;
            if (wait >= 500) {
                if (y == YZ_CONFIRM) {
                    gx = 1000 * s.plant.guide_x;
                    gap = 1000 * s.plant.guide_gap;
                    if (yz_sim_support(&s.plant)) supported = s.pilot.sd = true;
                } else {
                    rx = 1000 * s.plant.rear_x;
                    if (s.plant.crossed && s.plant.rear_x > .05f &&
                        fabsf(s.plant.rear_z - s.plant.height) < .001f)
                        rear = s.pilot.sd = true;
                }
            }
            if (wait > 1000) break;
        } else wait = 0;
        if (!yz_sim_tick(&s)) {
            /* A model violation is never counted as a controller fault or a pass. */
            last = "invalid";
            break;
        }
        if (pause && s.now == pause + YZ_TICK_MS && !s.motion.paused) exit(4);
    }
    if (pause && *pausephase == '-') exit(5);
    if (s.motion.stage == YZ_DONE && (!supported || !rear || !s.plant.rolled)) exit(2);
    printf("%s,%d,%d,%.2f,%.2f,%.3f,%.3f,%u,%s,%d,%s,%.3f,%.3f,%.3f,%.3f,%.3f,%u,%s\n",
           set, mm, sc, kd, load, cross, exitgrip, pause, yz_stage_name(s.motion.stage),
           s.motion.reason, last, gx, gap, rx, vel, torque, s.now, pausephase);
}

int main(int argc, char **argv)
{
    cascade = argc == 2 && !strcmp(argv[1], "--cascade");
    if (argc > 1 && !cascade) return 2;
    puts("set,mm,sc,kd,load,cross,exit,pause,stage,reason,prev,guide_x_mm,gap_mm,rear_x_mm,speed,torque,ms,pause_stage");
    for (int h = 100; h <= 200; h += 50) {
        trial("legacy", h, h, 1.5f, 2.50f, 1, 1, 0);
        for (int n = 5; n <= 15; ++n) trial("load", h, h, 2, n * .25f, 1, 1, 0);
        for (int n = 90; n <= 100; ++n) trial("cross", h, h, 2, 2.5, n * .01f, 1, 0);
        for (int n = 1; n <= 10; ++n) trial("exit", h, h, 2, 2.5, 1, n * .1f, 0);
        for (int n = 100; n <= 200; n += 50) trial("height", h, n, 2, 2.5, 1, 1, 0);
        nt = 0;
        trial("base", h, h, 2, 2.5, 1, 1, 0);
        if (nt < 89) exit(6);
        for (unsigned i = 0; i < 89; ++i)
            trial("pause", h, h, 2, 2.5, 1, 1, times[i * (nt - 1) / 88]);
    }
    return 0;
}
