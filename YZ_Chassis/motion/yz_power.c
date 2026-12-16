#include "yz_power.h"
#include <math.h>

bool yz_power_valid(const YzPowerModel *p)
{
    return p && p->budget_w > 0 && p->budget_w <= YZ_RMUL_WHEEL_W &&
           p->idle_w >= 0 && p->idle_w < p->budget_w &&
           isfinite(p->motion_w) && p->motion_w > 0 &&
           isfinite(p->copper_w) && p->copper_w > 0;
}

static float estimate(const YzPowerModel *p, const YzOutput *o, const YzFeedback *fb,
                      float *a, float *b)
{
    float loss = 0, shaft = 0;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const float x = fabsf((float)o->current[i]) * 0.001f;
        loss += x*x;
        shaft += x * fabsf(fb->wheel[i].speed) * 0.001f;
    }
    *a = p->copper_w * loss;
    *b = p->motion_w * shaft;
    return p->idle_w + *a + *b;
}

bool yz_limit_wheels(const YzPowerModel *p, YzChassis *c, const YzFeedback *fb,
                     float dt, YzPowerReport *out)
{
    if (!yz_power_valid(p) || !c || !fb || !out || !(c->out.active & YZ_WHEELS) ||
        !(dt > 0 && isfinite(dt))) return false;
    float a, b;
    const float demand = estimate(p, &c->out, fb, &a, &b);
    if (!isfinite(demand)) return false;
    *out = (YzPowerReport){demand, demand, 1};
    if (demand <= p->budget_w) return true;
    /* 解 a*s² + b*s = 可用功率，四轮共用同一比例，向零取整。 */
    const float available = p->budget_w - p->idle_w;
    const float divisor = b + sqrtf(b*b + 4*a*available);
    if (!isfinite(divisor) || divisor <= 0) return false;
    const float scale = fminf(1, 2*available / divisor);
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        c->out.current[i] = (int16_t)(c->out.current[i] * scale);
        if (c->pi[i].PID.OutputFeedbackPending &&
            !Chassis_SpeedControl_ApplyOutputFeedback(&c->pi[i], c->out.current[i], dt))
            return false;
    }
    out->scale = scale;
    out->estimated_w = estimate(p, &c->out, fb, &a, &b);
    return isfinite(out->estimated_w) && out->estimated_w <= p->budget_w + 0.0001f;
}
