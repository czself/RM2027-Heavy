/* 只在主机仿真中使用。虚拟操作手只改 ET08 摇杆，不写控制状态。 */
#include "slalom.h"
#include "yz_plant.h"
#include <math.h>

typedef struct { float x, y; } Point;
static const Point markers[] = {{6, 1}, {0, 2}, {6, 3}, {0, 4}};
static const float radius = 0.75f;
static const float pi = 3.141592654f;
static const Point finish = {6, 5};

static float dist(Point a, Point b)
{
    return hypotf(a.x - b.x, a.y - b.y);
}

static Point line(Point a, Point b, float t)
{
    return (Point){a.x + (b.x - a.x)*t, a.y + (b.y - a.y)*t};
}

/* 从起点到终点，四个标志点依次从右、左、右、左绕过。参数为沿参考线的距离。 */
static Point route(float at)
{
    Point a = {0, 0};
    for (unsigned i = 0; i < 4; ++i) {
        Point c = markers[i], b = {c.x, c.y - radius};
        float len = dist(a, b);
        if (at <= len) return line(a, b, at/len);
        at -= len;
        if (at < pi * radius) {
            float phi = at/radius;
            return (Point){c.x + (i % 2 ? -1 : 1) * radius * sinf(phi), c.y - radius*cosf(phi)};
        }
        at -= pi * radius;
        a = (Point){c.x, c.y + radius};
    }
    return line(a, finish, fminf(1, at/dist(a, finish)));
}

static int stick(float v)
{
    if (fabsf(v) < 0.001f) return 0;
    return (int)lroundf(copysignf(100 + 560 * fminf(1, fabsf(v)), v));
}

/* 车体原点在两轴中点。按保存姿态的可见底盘包络向上取整，
 * 车头 390 mm、车尾 300 mm、半宽 310 mm。假设圆柱半径 50 mm。 */
static float clearance(Point p, float yaw, Point marker)
{
    float u = marker.x - p.x, v = marker.y - p.y;
    float x = u*cosf(yaw) + v*sinf(yaw), y = -u*sinf(yaw) + v*cosf(yaw);
    float dx = fmaxf(-0.30f - x, x - 0.39f), dy = fabsf(y) - 0.31f;
    return hypotf(fmaxf(dx, 0), fmaxf(dy, 0)) + fminf(fmaxf(dx, dy), 0) - 0.05f;
}

bool yz_slalom(FILE *file, bool cascade)
{
    YzSim s;
    if (!(cascade ? yz_sim_cascade : yz_sim_init)(&s, YZ_ALL, 0)) return false;
    const YzPlant *p = &s.plant;
    unsigned passed = 0;
    float progress = 0, travelled = 0, min_gap = 20, peak = 0;
    uint32_t settled = 0;
    if (file) fputs("ms,stage,sa,sd,x_m,y_m,yaw_rad,vx_mps,vy_mps,rc_forward,rc_left,"
                    "wheel_estimate_w,min_gap_m,passed,speed_mps,distance_m\n", file);
    while (s.now < 65000) {
        s.pilot.sa = s.now >= 120;
        Point a = {p->x, p->y};
        if (s.now >= 300) {
            /* 在最近的路径点前方取一个目标。最后一段允许收杆减速。 */
            float best = dist(a, route(progress));
            for (unsigned i = 0; i < 20; ++i) {
                float next = dist(a, route(progress + .005f));
                if (next >= best) break;
                best = next;
                progress += .005f;
            }
            Point aim = route(progress + .36f);
            float k = fmaxf(dist(a, aim), passed == 4 && dist(a, finish) < .6f ? .40f : .001f);
            float u = (aim.x - a.x) / k, v = (aim.y - a.y) / k;
            s.pilot.ch[2] = stick(u*cosf(p->yaw) + v*sinf(p->yaw));
            s.pilot.ch[3] = stick(-u*sinf(p->yaw) + v*cosf(p->yaw));
        }
        if (!yz_sim_tick(&s) || s.motion.stage == YZ_FAULT) return false;
        Point b = {p->x, p->y};
        travelled += dist(a, b);
        peak = fmaxf(peak, s.motion.power.estimated_w);
        for (unsigned i = 0; i < 4; ++i)
            min_gap = fminf(min_gap, clearance(b, p->yaw, markers[i]));
        if (min_gap < 0.005f || peak > 50.001f) return false;
        if (passed < 4 && b.y >= markers[passed].y) {
            Point post = markers[passed];
            float side = passed % 2 ? -1 : 1;
            if (a.y >= post.y || side * (b.x - post.x) <= 0) return false;
            printf("Post %u: %s, x=%.3f m at %.3f s\n", passed + 1,
                   passed % 2 ? "left" : "right", b.x, s.now * .001f);
            ++passed;
        }
        float speed = hypotf(p->speed.ForwardMps, p->speed.LeftMps);
        if (file) fprintf(file,"%u,%s,%d,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.5f,%.5f,%.4f,"
                         "%.6f,%u,%.6f,%.6f\n", s.now, yz_stage_name(s.motion.stage),
                         s.radio.enabled, s.radio.proceed, b.x, b.y, p->yaw,
                         p->speed.ForwardMps, p->speed.LeftMps, s.radio.forward,
                         s.radio.left, s.motion.power.estimated_w, min_gap, passed, speed, travelled);
        if (passed == 4 && dist(b, finish) < 0.02f && speed < .02f) settled += YZ_TICK_MS;
        else settled = 0;
        if (settled >= 200) {
            printf("Slalom %.3f s incl. start/stop | %.3f m | min clearance %.1f mm | "
                   "peak %.3f m/s %.2f W | end error %.1f mm\n",
                   s.now * .001f, travelled, min_gap*1000, p->top_speed, peak, dist(b, finish)*1000);
            return p->top_speed > .95f && travelled >= 30;
        }
    }
    fprintf(stderr, "Slalom timeout at %.3f,%.3f passed=%u progress=%.2f\n",
            p->x, p->y, passed, progress);
    return false;
}
