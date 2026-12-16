/* 可选的主机仿真接口，供 tools/cycles.py 驱动。本文件不参与板端构建。
 * 保留同一个控制器、遥控链路和时钟。上阶使用几何接触，下阶从仿真器回读轮速。 */
#include "yz_plant.h"
#include <math.h>

static YzSim s;

int yz_cycle_init(void)
{
#ifdef YZ_TEST_CASCADE
    return yz_sim_cascade(&s, YZ_ALL, 0.2f);
#else
    return yz_sim_init(&s, YZ_ALL, 0.2f);
#endif
}

static int tick(void)
{
    if (!yz_sim_tick(&s) || s.motion.stage == YZ_FAULT) return 0;
    return 1;
}

static int arm(YzSwitch mode)
{
    s.pilot = (YzPilot){.sb = mode, .sc = YZ_UP};
    for (unsigned i = 0; i < 30; ++i) if (!tick()) return 0;
    if (s.motion.stage != YZ_READY) return 0;
    s.pilot.sa = true;
    for (unsigned i = 0; i < 45; ++i) if (!tick()) return 0;
    return s.motion.stage == (mode == YZ_UP ? YZ_WAIT : YZ_DRIVE);
}

int yz_cycle_climb(double info[6])
{
    /* 每次停车后将下一段场地的坐标原点放在前方 300 mm。 */
    YzPlant *p = &s.plant;
    p->x = -0.30f;
    p->height = 0.20f;
    p->crossed = p->rolled = p->guide_supported = p->touching = false;
    if (!arm(YZ_UP)) return 0;
    s.pilot.sd = true;
    unsigned wait = 0;
    for (unsigned i = 0; i < 4500; ++i) {
        const YzStage stage = s.motion.stage;
        if (stage == YZ_CONFIRM || stage == YZ_VERIFY) {
            wait += YZ_TICK_MS;
            if (wait > 100) s.pilot.sd = false;
            if (wait >= 500 && (stage == YZ_CONFIRM ? yz_sim_support(p) :
                p->crossed && p->rear_x > .05f && fabsf(p->rear_z - .20f) < .001f))
                s.pilot.sd = true;
            if (wait > 1500) return 0;
        } else wait = 0;
        if (!tick()) return 0;
        if (s.motion.stage == YZ_DONE) {
            if (!p->guide_supported || !p->crossed || !p->rolled ||
                fabsf(p->speed.ForwardMps) > .015f) return 0;
            info[0] = s.now;
            info[1] = p->x;
            info[2] = p->x - p->rear_x;
            info[3] = p->pitch;
            info[4] = p->guide_x - p->x;
            info[5] = p->guide_gap + YZ_GUIDE_RADIUS_M - YZ_WHEEL_RADIUS_M;
            if (!arm(YZ_DOWN)) return 0;
            p->height = 0;
            return 1;
        }
    }
    return 0;
}

int yz_cycle_flat(int stick, double front, double rear, double out[4])
{
    if (stick < -660 || stick > 660 || !isfinite(front) || !isfinite(rear)) return 0;
    s.pilot.ch[2] = stick;
    float k = YZ_P19_REDUCTION * YZ_RADPS_TO_RPM;
    if (fabs(front*k) > 32000 || fabs(rear*k) > 32000) return 0;
    s.plant.rpm[0] = -k * (float)front;
    s.plant.rpm[1] =  k * (float)front;
    s.plant.rpm[2] =  k * (float)rear;
    s.plant.rpm[3] = -k * (float)rear;
    if (!tick() || s.motion.stage != YZ_DRIVE) return 0;
    out[0] = s.now;
    out[1] = 0.5 * (s.plant.current[1] - s.plant.current[0]);
    out[2] = 0.5 * (s.plant.current[2] - s.plant.current[3]);
    out[3] = s.motion.power.estimated_w;
    return 1;
}
