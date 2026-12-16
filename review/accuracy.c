/* Compare both controllers with the same synthetic loads and measured plant state.
 * Wheel/track travel is integrated here without using the controller's phase clamp. */
#include "yz_plant.h"
#include <math.h>
#include <stdio.h>

typedef struct {
    double travel_error, peak_error, speed_sum, peak_excess, final_error;
    unsigned n;
} Metric;

static bool trial(bool cascade, int direction, Metric m[8])
{
    YzSim s;
    if (!(cascade ? yz_sim_cascade : yz_sim_init)(&s, YZ_ALL, 0)) return false;
    YzConfig cfg = s.motion.core.cfg;
    cfg.max_rotor_rpm = 430;
    cfg.wheel_pi.CurrentLimit = 980;
    if (!yz_motion_init(&s.motion, &cfg, &s.motion.tune)) return false;
    s.pilot.sb = YZ_MIDDLE;
    for (unsigned i = 0; i < 4; ++i) s.wheel_load[i] = 20 + 20 * i;
    if (direction < 0) {
        for (unsigned i = 0; i < 2; ++i) s.plant.q[i] -= .40f;
    }
    s.high_load = true;
    for (unsigned k = 0; k < 1050; ++k) {
        s.pilot.sa = s.now >= 120;
        s.pilot.sd = s.now >= 300;
        s.pilot.ch[2] = s.pilot.sd ? 660 * direction : 0;
        s.pilot.ch[1] = s.pilot.sd && s.now < 1300 ? 380 * direction : 0;
        if (s.pilot.sd) {
            s.leg_load_nm[0] = direction * .040f;
            s.leg_load_nm[1] = direction * .055f;
        }
        if (!yz_sim_tick(&s) || s.motion.stage == YZ_FAULT) return false;
        if (s.now <= 300) continue;
        if (s.motion.stage != YZ_MANUAL) return false;
        const YzPlant *p = &s.plant;
        for (unsigned id = 0; id < 8; ++id) {
            Metric *a = m + id;
            double goal, speed;
            if (id < 4) {
                const int sign = id == 0 || id == 3 ? -1 : 1;
                goal = sign * s.motion.body.ForwardMps / YZ_WHEEL_RADIUS_M;
                speed = p->rpm[id] / (YZ_P19_REDUCTION * YZ_RADPS_TO_RPM);
            } else if (id < 6) {
                const int sign = id == 4 ? -1 : 1;
                goal = 2 * sign * s.motion.pulley_radps;
                speed = 2 * sign * p->pulley[id-4];
            } else {
                unsigned i = id - 6;
                a->travel_error = s.motion.target[i] - p->q[i];
                speed = p->qdot[i];
                goal = s.now < 1300 ? -.30 * direction : 0;
            }
            if (id < 6) a->travel_error += (goal - speed) * .004;
            a->peak_error = fmax(a->peak_error, fabs(a->travel_error));
            a->final_error = fabs(a->travel_error);
            if (s.now > 700 && (id < 6 || s.now < 1250))
                a->peak_excess = fmax(a->peak_excess, copysign(1, goal) * speed - fabs(goal));
            if (id < 6 ? s.now > 3200 : (s.now > 700 && s.now < 1250)) {
                a->speed_sum += fabs(goal - speed);
                ++a->n;
            }
        }
    }
    return true;
}

int main(void)
{
    puts("dir,id,baseline_peak_rad,cascade_peak_rad,baseline_final_rad,cascade_final_rad,"
         "baseline_mae_radps,cascade_mae_radps,baseline_excess_radps,cascade_excess_radps");
    unsigned failed = 0;
    for (int direction = 1; direction >= -1; direction -= 2) {
        Metric base[8] = {0}, loop[8] = {0};
        if (!trial(false, direction, base) || !trial(true, direction, loop)) return 2;
        for (unsigned i = 0; i < 8; ++i) {
            const Metric a = base[i], b = loop[i];
            if (!a.n || !b.n) return 3;
            printf("%d,%u,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f\n", direction, i + 1,
                a.peak_error, b.peak_error, a.final_error, b.final_error,
                a.speed_sum / a.n, b.speed_sum / b.n, a.peak_excess, b.peak_excess);
            const double peak_limit = i < 4 ? .05 : (i < 6 ? .10 : .001);
            if (!(b.peak_error < a.peak_error && b.peak_error < peak_limit &&
                  b.speed_sum / b.n < .03 && b.peak_excess < .06 &&
                  (i < 6 ? b.final_error < a.final_error : b.final_error < .001))) ++failed;
        }
    }
    return failed != 0;
}
