/* 脱机换算单侧后腿。三次读数必须在同一连续编码器区间内，禁止跨周。 */
#include "yz_geometry.h"
#include "yz_motion.h"
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static bool number(const char *arg, float *value)
{
    char *end;
    errno = 0;
    *value = strtof(arg, &end);
    return !errno && end != arg && !*end && isfinite(*value);
}

int main(int argc, char **argv)
{
    float degrees, ref, extended, retracted;
    if (argc != 5 || !number(argv[1], &degrees) || !number(argv[2], &ref) ||
        !number(argv[3], &extended) || !number(argv[4], &retracted)) {
        fputs("Usage: yz_calibrate home_deg motor_home_rad motor_extended_rad motor_retracted_rad\n"
              "Use measured, continuous angles at independently verified safe poses. No CAN I/O.\n", stderr);
        return 2;
    }
    const float home = degrees * 0.01745329252f;
    const int sign = extended < retracted ? 1 : -1;
    const float zero = ref - sign * home;
    const float lo = sign * (extended - zero), hi = sign * (retracted - zero);
    YzPoint d, upper, lower;
    if (!(lo < home && home < hi && lo >= -1.831f && hi < 0) ||
        !yz_axle_delta(home, 0, &d) || !yz_axle_delta(hi, 0, &upper) ||
        !yz_axle_delta(lo, 0, &lower) || upper.z <= 0.01162f || d.z >= 0.075f ||
        !(lower.z > d.z && d.z > upper.z)) {
        fputs("Check angle units, encoder wrap, home within both samples and CAD clearance.\n", stderr);
        return 1;
    }
    printf("sign=%+d zero_rad=%.7f min_rad=%.7f max_rad=%.7f home_rad=%.7f\n",
           sign, zero, lo, hi, home);
    printf("Level ground projection=%.3f mm, chassis pitch=%.3f deg\n",
           1000 * hypotf(d.x, d.z), -57.2957795 * atan2f(d.z, d.x));
    float pitch;
    if (!yz_guide_pitch(YZ_WHEEL_RADIUS_M, &pitch)) return 1;
    for (int i = YZ_DOWN; i >= YZ_UP; --i) {
        float q, support, h = yz_step_height((YzSwitch)i);
        if (!yz_crank_for_height(h, 0, &q) || !yz_crank_for_height(h, pitch, &support))
            return 1;
        printf("%.0f mm: crank=%.5f support=%.5f rad, %s\n", h * 1000, q, support,
               q >= lo && support <= home ? "within this side's angular range" : "out of range");
    }
    puts("Geometry only. Check both sides, hardware limits and load independently.");
    return 0;
}
