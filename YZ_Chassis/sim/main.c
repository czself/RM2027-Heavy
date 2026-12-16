#include "yz_plant.h"
#include "slalom.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void trace(FILE *file, const YzSim *s)
{
    if (!file) return;
    const YzPlant *p = &s->plant;
    const YzMotion *m = &s->motion;
    float lag[YZ_SIDES] = {0};
    if (m->core.out.active & YZ_LEGS)
        for (unsigned i = 0; i < YZ_SIDES; ++i) {
            const YzLeg *l = &m->core.cfg.leg[i];
            const float q = (m->core.out.leg_rad[i] - l->zero_rad) * l->dm.motor.sign;
            lag[i] = fabsf(q - p->q[i]);
        }
    fprintf(file, "%u,%s,%d,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,"
            "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%d,%d,%d,%.6f,%.6f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.5f,"
            "%.6f,%.6f,%.7f,%.7f,%u,%u,%u\n",
            s->now, yz_stage_name(m->stage), s->radio.enabled, s->radio.proceed,
            p->x, p->y, p->yaw, p->speed.ForwardMps, p->speed.LeftMps, p->speed.YawRadps,
            p->front_z, p->rear_x, p->rear_z, p->pitch, p->guide_x, p->guide_gap,
            p->q[0], p->q[1], p->torque[0], p->torque[1], m->distance_m,
            p->current[0], p->current[1], p->current[2], p->current[3],
            p->pulley[0], p->pulley[1], s->radio.forward,
            s->radio.left, s->radio.yaw, s->radio.extend,
            m->power.requested_w, m->power.estimated_w, m->power.scale,
            m->body.ForwardMps, m->pulley_radps, lag[0], lag[1],
            (unsigned)m->free_running, (unsigned)m->confirmed_down, (unsigned)s->frames.count);
}

static void show(const YzSim *s)
{
    const YzPlant *p = &s->plant;
    printf("%5u ms  %-9s x=%7.1f mm  rear=%7.1f mm  q=%7.2f deg  pitch=%6.2f deg  gap=%6.2f mm\n",
           s->now, yz_stage_name(s->motion.stage), p->x*1000, p->rear_x*1000,
           p->q[0]*57.29578f, p->pitch*57.29578f, p->guide_gap*1000);
}

static void trace_axes(FILE *file, const YzSim *s)
{
    if (!file) return;
    const YzChassis *c = &s->motion.core;
    for (unsigned i = 0; i < (c->cfg.groups == YZ_ALL ? 8u : 4u); ++i) {
        const YzAxis *a = i < 4 ? &c->wheel_axis[i] :
                          i < 6 ? &c->track_axis[i-4] : &c->leg_axis[i-6];
        fprintf(file, "%u,%s,%u,%.7f,%.7f,%.7f,%.8f\n", s->now, yz_stage_name(s->motion.stage),
                i + 1, a->nominal, a->request, a->measured, a->angle_error);
    }
}

static bool run(unsigned mm, uint8_t groups, FILE *csv, bool cascade)
{
    YzSim s;
    if (!(cascade ? yz_sim_cascade : yz_sim_init)(&s, groups, mm / 1000.0f)) return false;
    s.pilot.sb = mm ? YZ_UP : YZ_DOWN;
    s.pilot.sc = mm == 200 ? YZ_UP : (mm == 150 ? YZ_MIDDLE : YZ_DOWN);
    if (csv && cascade) fputs("ms,stage,id,nominal_radps,target_radps,measured_radps,error_rad\n", csv);
    else if (csv) fputs("ms,stage,sa,sd,x_m,y_m,yaw_rad,vx_mps,vy_mps,yaw_radps,front_rise_m,"
        "rear_x_m,rear_rise_m,pitch_rad,guide_x_m,guide_gap_m,left_q_rad,right_q_rad,"
        "left_nm,right_nm,stage_travel_m,fr_raw,fl_raw,rl_raw,rr_raw,left_pulley_radps,right_pulley_radps,"
        "rc_forward,rc_left,rc_yaw,rc_extend,wheel_demand_w,wheel_estimate_w,power_scale,"
        "target_vx_mps,target_pulley_radps,left_lag_rad,right_lag_rad,free_running,confirmed_down,can_tx_count\n", csv);
    if (mm) printf("\nStep %u mm | synthetic SBUS, CAN and terrain\n", mm);
    else printf("Flat drive | synthetic SBUS and CAN1 | %u motors\n", groups == YZ_ALL ? 8u : 4u);
    bool confirmed = false, arrived = false, forward = false, left = false, turn = false;
    unsigned wait = 0;
    while (s.now < 18000) {
        YzStage prev = s.motion.stage;
        if (s.now >= 120) s.pilot.sa = true;
        if (mm) {
            if (s.now >= 300) s.pilot.sd = true;
            if (prev == YZ_CONFIRM || prev == YZ_VERIFY) {
                wait += YZ_TICK_MS;
                /* 虚拟操作手必须看见几何支撑，演示真实遥控的下拨再上拨。 */
                if (wait > 100) s.pilot.sd = false;
                if (wait >= 500) {
                    if (prev == YZ_CONFIRM && yz_sim_support(&s.plant))
                        confirmed = s.pilot.sd = true;
                    if (prev == YZ_VERIFY && s.plant.crossed && s.plant.rear_x > 0.05f &&
                        fabsf(s.plant.rear_z - s.plant.height) < 0.001f)
                        arrived = s.pilot.sd = true;
                }
                if (wait > 1500) {
                    fputs("Virtual operator could not verify support.\n", stderr);
                    return false;
                }
            } else wait = 0;
        } else {
            s.pilot.ch[2] = s.now >= 300 && s.now < 2300 ? 660 : 0;
            s.pilot.ch[3] = s.now >= 3500 && s.now < 5500 ? 660 : 0;
            s.pilot.ch[0] = s.now >= 6700 && s.now < 8700 ? 660 : 0;
        }
        bool valid = yz_sim_tick(&s);
        if (cascade) trace_axes(csv, &s);
        else trace(csv, &s);
        if (mm && s.motion.stage != prev) show(&s);
        if (!valid || s.motion.stage == YZ_FAULT) {
            show(&s);
            fprintf(stderr, "Simulation fault: reason=%d core=%d angle_id=%u model_ok=%d\n",
                    s.motion.reason, s.motion.core.state, s.motion.core.angle_fault_id, valid);
            return false;
        }
        const YzPlant *p = &s.plant;
        if (mm && s.motion.stage == YZ_DONE) {
            printf("Guide confirmed=%d, rear rolled=%d, cleared=%d, peak leg skew=%.3f deg\n",
                   confirmed, p->rolled, p->crossed, p->max_skew*57.29578f);
            return confirmed && arrived && p->crossed && p->rolled && p->guide_supported &&
                   fabsf(p->rear_z - p->height) < 0.001f && p->rear_x > 0.05f &&
                   fabsf(p->speed.ForwardMps) < 0.015f && p->max_skew < s.motion.tune.skew_rad;
        }
        if (!mm) {
            if (s.now == 2200) forward = p->speed.ForwardMps > 0.9f;
            if (s.now == 5400) left = p->speed.LeftMps > 0.9f;
            if (s.now == 8600) turn = p->speed.YawRadps > 1.35f;
            if (s.now == 2200 || s.now == 5400 || s.now == 8600 || s.now == 10000)
                printf("%5u ms  forward=%6.3f m/s  left=%6.3f m/s  yaw=%6.3f rad/s\n",
                       s.now, p->speed.ForwardMps, p->speed.LeftMps, p->speed.YawRadps);
            if (s.now == 10000)
                return forward && left && turn && fabsf(p->speed.YawRadps) < 0.01f;
        }
    }
    return false;
}

int main(int argc, char **argv)
{
    puts("YZ | offline kinematic test, no hardware I/O");
    bool ok;
    const bool cascade = argc > 1 && !strcmp(argv[1], "--cascade");
    if (cascade) { ++argv; --argc; }
    if (argc == 1) ok = run(0, YZ_WHEELS, NULL, cascade) && run(0, YZ_ALL, NULL, cascade) &&
        run(100, YZ_ALL, NULL, cascade) && run(150, YZ_ALL, NULL, cascade) &&
        run(200, YZ_ALL, NULL, cascade) && yz_slalom(NULL, cascade);
    else {
        const bool slalom = !strcmp(argv[1], "slalom");
        const bool wheels = !strcmp(argv[1], "wheels");
        unsigned mm = 0;
        int pos = 2;
        if (argc > 2 && !strcmp(argv[1], "step") &&
            (!strcmp(argv[2], "100") || !strcmp(argv[2], "150") || !strcmp(argv[2], "200"))) {
            mm = (unsigned)atoi(argv[2]);
            pos = 3;
        } else if (!slalom && !wheels && strcmp(argv[1], "drive")) {
            fputs("Usage: yz_sim [--cascade] [wheels|drive|slalom [trace.csv] | step 100|150|200 [trace.csv]]\n", stderr);
            return 2;
        }
        if (argc > pos + 1) return 2;
        FILE *file = argc > pos ? fopen(argv[pos], "w") : NULL;
        if (argc > pos && !file) { perror(argv[pos]); return 2; }
        ok = slalom ? yz_slalom(file, cascade) : run(mm, wheels ? YZ_WHEELS : YZ_ALL, file, cascade);
        if (file) {
            if (ferror(file)) ok = false;
            if (fclose(file)) ok = false;
        }
    }
    puts(ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
