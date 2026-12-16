/* Offline chassis geometry preview. No HAL and no device addresses. */
#include "yz_geometry.h"
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static bool number(const char *s, float *out)
{
    char *end;
    errno = 0;
    float n = strtof(s, &end);
    if (end == s || *end || errno || !isfinite(n)) return false;
    *out = n;
    return true;
}

int main(int argc, char **argv)
{
    float arg[5] = {1, 0, 0, 0, 0};
    if (argc != 1 && argc != 4 && argc != 6) {
        fprintf(stderr, "Usage: yz_preview [forward_mps left_mps yaw_radps [pulley_L_radps pulley_R_radps]]\n");
        return 2;
    }
    for (int i = 1; i < argc; ++i) if (!number(argv[i], &arg[i-1])) return 2;
    MecanumWheel_InitTypeDef g;
    float q;
    WheelSpeed_TypeDef w;
    const ChassisVelocity_TypeDef v = {arg[0], arg[1], arg[2]};
    if (!yz_flat_geometry(&g, &q) || !MecanumWheel_Inverse(&g, &v, &w)) return 2;
    float rpm[WHEEL_COUNT];
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        rpm[i] = w.Radps[i] * YZ_P19_REDUCTION * YZ_RADPS_TO_RPM;
        if (!isfinite(rpm[i])) return 2;
    }
    float l = yz_track_motor_radps(arg[3]), r = yz_track_motor_radps(arg[4]);
    if (!isfinite(l) || !isfinite(r)) return 2;
    printf("CAD flat: radius=%.2f mm, track=%.2f mm, wheelbase=%.3f mm, crank=%.4f deg\n",
           g.WheelRadiusM*1000, g.TrackWidthM*1000, g.WheelbaseM*1000, q*57.295779513);
    printf("Body: forward=%.3f m/s, left=%.3f m/s, yaw=%.3f rad/s\n", arg[0], arg[1], arg[2]);
    puts("Unscaled targets before installation signs. P19 assumed. No hardware output.");
    static const char *const name[] = {"FR", "FL", "RL", "RR"};
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
        printf("  %s  wheel=%8.3f rad/s  rotor=%9.2f rpm\n", name[i], w.Radps[i], rpm[i]);
    printf("  Track motor: left=%.3f rad/s, right=%.3f rad/s\n", l, r);
    return 0;
}
