#include "yz_cascade.h"
#include <math.h>

void yz_count_rotor(YzEncoder *e, unsigned raw, uint32_t gap_ms, float rpm_bound)
{
    if (!e) return;
    if (raw >= YZ_COUNTS || !(rpm_bound > 0) || !isfinite(rpm_bound)) {
        ++e->epoch;
        e->valid = false;
        return;
    }
    int d = (int)raw - (int)e->raw;
    if (d > YZ_COUNTS / 2) d -= YZ_COUNTS;
    if (d < -YZ_COUNTS / 2) d += YZ_COUNTS;
    /* 毫秒时间戳有一拍取整误差。若可能已经转过半圈，符号不唯一。 */
    const float bound = (gap_ms + 1.0f) * rpm_bound * (YZ_COUNTS / 60000.0f);
    if (!e->valid || gap_ms > YZ_PHASE_MAX_AGE_MS || !(bound < YZ_COUNTS / 2) ||
        d == YZ_COUNTS / 2 || d == -YZ_COUNTS / 2 || fabsf((float)d) > bound + 32.0f) {
        ++e->epoch;
        e->counts = 0;
    } else {
        e->counts += (uint32_t)d;
    }
    e->raw = (uint16_t)raw;
    e->valid = true;
}

bool yz_count_delta(uint32_t now, uint32_t before, float reduction, float *delta)
{
    if (!delta || !isfinite(reduction) || reduction < 1) return false;
    const uint32_t d = now - before;
    const float n = d < UINT32_C(0x80000000) ? (float)d : -(float)(before - now);
    if (fabsf(n) > YZ_COUNTS * 2) return false;
    *delta = n * (6.28318530718f / YZ_COUNTS) / reduction;
    return true;
}

bool yz_track_delta(float now, float before, float wrap, float vmax, uint32_t dt, float *delta)
{
    if (!delta || !isfinite(now) || !isfinite(before) || !isfinite(wrap) || !(wrap > 0) ||
        !(vmax > 0) || dt > YZ_PHASE_MAX_AGE_MS) return false;
    float d = now - before;
    const float bound = vmax * ((dt + 1) * .001f) + .002f;
    if (!(bound < wrap * .5f)) return false;
    if (d > wrap * .5f) d -= wrap;
    if (d < -wrap * .5f) d += wrap;
    if (fabsf(d) > bound) return false;
    *delta = d;
    return true;
}

bool yz_phase_valid(YzPhaseTune t, float limit)
{
    return isfinite(limit) && t.kp > 0 && isfinite(t.kp) &&
           t.kp * (YZ_PHASE_MAX_AGE_MS * .001f) < 1 &&
           t.trim_radps > 0 && t.trim_radps < limit && isfinite(t.trim_radps / t.kp);
}

/* 用本段的目标角增量减去实际角增量，只保留有界误差，长时间运行也不会
 * 丢失小角度分辨率。停车、换向不追赶旧里程，速度校正不能反向驱动。 */
bool yz_follow_rotation(YzAxis *a, YzPhaseTune t, float limit, float nominal,
                        float measured, float delta_rad, uint32_t stamp)
{
    if (!a || !yz_phase_valid(t, limit) || !isfinite(nominal) || !isfinite(measured) ||
        !isfinite(delta_rad) || fabsf(nominal) > limit + 1e-4f) return false;
    const uint32_t dt = stamp - a->stamp;
    /* 独立麦轮逐帧展开。控制拍跨过一次被丢弃的反馈时，两次观察
     * 可以比最新帧的年龄多一个 4 ms 控制周期。轮端仍检查帧龄及连续段号。 */
    if (a->active && dt > YZ_PHASE_MAX_AGE_MS &&
        (!a->drive_wheel || dt > YZ_PHASE_MAX_AGE_MS + 4u || t.kp * (dt * .001f) >= 1))
        return false;
    if (!a->weak || nominal * a->nominal <= 0 || fabsf(measured) > .07f) a->resting = false;
    if (!a->active || nominal * a->nominal <= 0 || a->reanchor || a->resting) {
        /* 同一份反馈上已经换向，下一次新样本跨过了换向时刻。
         * 先以它建立新原点，不把上一方向的惯性位移归给当前目标。 */
        a->reanchor = a->active && !dt;
        a->angle_error = 0;
        a->blocked_ms = a->loaded_ms = 0;
        a->expected_travel = a->actual_travel = 0;
    } else if (dt) {
        const float e = a->angle_error + a->nominal * (dt * .001f) - delta_rad;
        const float bound = t.trim_radps / t.kp;
        a->angle_error = fminf(bound, fmaxf(-bound, e));
        /* 用净位移判断堵转。卡在齿隙内来回抖动不能反复清零计时。 */
        a->expected_travel += fabsf(a->nominal) * (dt * .001f);
        a->actual_travel += copysignf(1, a->nominal) * delta_rad;
        a->blocked_ms += dt;
        if (a->drive_wheel && a->loaded && fabsf(measured) <= .07f) a->loaded_ms += dt;
        if (a->blocked_ms >= 300) {
            if (a->drive_wheel) {
                /* 角度落后只参与串级修正。小残量轮不动时将该轮给定清零，
                 * 让 PI 清积分。主力轮同时满足持续出力和近乎静止才锁停。 */
                if (fabsf(a->actual_travel) < .01f) {
                    if (a->weak && fabsf(measured) <= .07f) {
                        a->resting = true;
                        a->angle_error = 0;
                    } else if (a->loaded_ms >= 120) {
                        a->stalled = true;
                        return false;
                    }
                }
            } else if (a->expected_travel >= .045f && a->actual_travel < .10f * a->expected_travel) {
                a->stalled = true;
                return false;
            }
            a->blocked_ms = a->loaded_ms = 0;
            a->expected_travel = a->actual_travel = 0;
        }
    }
    const float u = nominal + t.kp * a->angle_error;
    a->request = nominal > 0 ? fmaxf(0, fminf(limit, u)) : fminf(0, fmaxf(-limit, u));
    if (a->resting) a->request = 0;
    a->nominal = nominal;
    a->measured = measured;
    a->stamp = stamp;
    a->active = true;
    return true;
}
