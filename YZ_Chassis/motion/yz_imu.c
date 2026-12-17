#include "yz_imu.h"
#include "yz_tuning.h"

#include <math.h>

enum { ZERO_SAMPLES = 300, REJOIN_SAMPLES = 20, MAX_AGE_MS = 8 };

static float clamp(float x, float bound) { return fminf(bound, fmaxf(-bound, x)); }
static YzVec3 sub(YzVec3 a, YzVec3 b) { return (YzVec3){a.x-b.x, a.y-b.y, a.z-b.z}; }
static YzVec3 scale(YzVec3 a, float k) { return (YzVec3){a.x*k, a.y*k, a.z*k}; }
static YzVec3 blend(YzVec3 a, YzVec3 b, float k) { return sub(a, scale(sub(a, b), k)); }
static float dot(YzVec3 a, YzVec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
static float norm(YzVec3 a) { return sqrtf(dot(a, a)); }
static YzVec3 cross(YzVec3 a, YzVec3 b)
{
    return (YzVec3){a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}

/* 每次增量有界，两次已规约角度作差也至多跨一个周期。 */
static float wrap(float x)
{
    const float pi = 3.14159265f;
    if (x > pi) return x - 2*pi;
    if (x < -pi) return x + 2*pi;
    return x;
}

void yz_imu_release(YzImu *a)
{
    a->reference_rad = a->heading_rad;
    a->integral = a->trim_radps = a->command_radps = 0;
    if (a->usable) a->mode = YZ_IMU_READY;
}

static void reject(YzImu *a)
{
    ++a->rejected;
    a->streak = a->zero_count = 0;
    a->usable = a->have_sample = false;
    a->mode = YZ_IMU_DEGRADED;
    a->wheel_weight = 0;
    yz_imu_release(a);
}

/* 只有关停且各轮静止才估计零偏。上向只在首次静止标定时建立，
 * 以后倾斜停车不能改变安装轴。运行期间绝不把缓慢转向学成零偏。 */
static void calibrate(YzImu *a, const YzImuSample *s, float g, bool still)
{
    const YzVec3 w = s->gyro_radps, v = s->accel_g;
    if (!still || fabsf(g - 1) > .06f || norm(w) > .05f ||
        (a->zero_count && (norm(sub(w, a->mean_w)) > .015f ||
                           norm(sub(v, a->mean_a)) > .04f))) {
        a->zero_count = 0;
        return;
    }
    const float k = 1.0f / ++a->zero_count;
    a->mean_w = blend(a->mean_w, w, k);
    a->mean_a = blend(a->mean_a, v, k);
    if (a->zero_count < ZERO_SAMPLES) return;
    if (!a->calibrated) {
        a->up = a->vertical = scale(a->mean_a, 1.0f / norm(a->mean_a));
        a->bias = a->mean_w;
        a->calibrated = true;
    } else if (norm(sub(a->mean_w, a->bias)) < .01f) {
        a->bias = blend(a->bias, a->mean_w, .2f);
    }
    a->zero_count = 0;
}

void yz_imu_feed(YzImu *a, const YzImuSample *s, uint32_t now,
                 bool allow_zero, float wheel_radps)
{
    if (!a) return;
    if (!s || now - s->stamp_ms > MAX_AGE_MS) {
        reject(a);
        return;
    }
    const float g = norm(s->accel_g), w = norm(s->gyro_radps);
    if (!(g >= .40f && g <= 2.5f && w <= 4.0f)) {
        reject(a);
        return;
    }
    const uint32_t ms = s->stamp_ms - a->stamp_ms;
    if (a->have_sample && (!ms || ms > MAX_AGE_MS)) {
        reject(a);
        return;
    }
    const float dt = a->have_sample ? .001f * ms : 0;
    a->stamp_ms = s->stamp_ms;
    a->have_sample = true;
    ++a->good;
    a->wheels_valid = isfinite(wheel_radps) && fabsf(wheel_radps) <= 3;
    a->wheel_radps = a->wheels_valid ? wheel_radps : 0;
    calibrate(a, s, g, allow_zero && fabsf(a->wheel_radps) < .02f);
    if (!a->calibrated) {
        a->mode = YZ_IMU_ZEROING;
        return;
    }

    const YzVec3 omega = sub(s->gyro_radps, a->bias);
    /* 在传感器坐标系积分重力方向。仅在低动态条件下用加计缓慢校正。
     * 倾角是相对静止平面的总倾斜量，不假设板上 X 轴指向车头。 */
    YzVec3 v = sub(a->vertical, scale(cross(omega, a->vertical), dt));
    if (fabsf(g-1) < .08f)
        v = blend(v, scale(s->accel_g, 1/g), dt / (.65f + dt));
    a->vertical = scale(v, 1/norm(v));
    const float level = dot(a->up, a->vertical);
    a->tilt_rad = atan2f(norm(cross(a->up, a->vertical)), level);

    /* 正左转。轮速只能提供短时角速度约束，不能校正绝对航向。 */
    const float gyro = dot(omega, a->up);
    a->gyro_radps = gyro;
    a->gap_radps = a->wheels_valid ? wheel_radps - gyro : 0;
    const float gap = fabsf(a->gap_radps);
    a->wheel_weight = a->wheels_valid ? .12f * fmaxf(0, 1 - gap/.15f) : 0;
    const float rate = gyro + a->wheel_weight * a->gap_radps;
    const float alpha = a->streak ? dt / (.015f + dt) : 1;
    a->fused_radps += alpha * (rate - a->fused_radps);
    /* 持续打滑的轮速偏差不能积分成车头角。融合角速度只给快环。 */
    a->heading_rad = wrap(a->heading_rad + gyro * dt);

    /* 明显反向、严重不一致或离开平地时只旁路附加修正。 */
    if (gap > .85f || (gyro * a->wheel_radps < 0 && fabsf(gyro) > .12f &&
                      fabsf(a->wheel_radps) > .12f) || level < .94f) {
        ++a->conflicts;
        a->streak = 0;
        a->usable = false;
        a->mode = YZ_IMU_DEGRADED;
        yz_imu_release(a);
        return;
    }
    if (a->streak < REJOIN_SAMPLES) ++a->streak;
    if (!a->usable) {
        a->usable = a->streak == REJOIN_SAMPLES;
        if (a->usable && (a->rejected || a->conflicts)) ++a->recoveries;
        a->mode = a->usable ? YZ_IMU_READY : YZ_IMU_SETTLING;
        yz_imu_release(a);
    }
}

bool yz_imu_angles(const YzImu *a, YzVec3 forward, float *pitch, float *roll)
{
    if (!a || !pitch || !roll || !a->calibrated || !a->have_sample) return false;
    /* 将车头方向投影到开机标定的水平面，拒绝与上向平行或未指定的向量。 */
    const YzVec3 planar = sub(forward, scale(a->up, dot(a->up, forward)));
    const float length = norm(planar);
    if (!(length > .25f * norm(forward)) || !isfinite(length)) return false;
    const YzVec3 front = scale(planar, 1/length);
    const float x = dot(a->vertical, front);
    const float y = dot(a->vertical, cross(a->up, front));
    const float z = dot(a->vertical, a->up);
    if (y*y + z*z < .0001f) return false;
    *pitch = atan2f(x, sqrtf(y*y + z*z));
    *roll = atan2f(y, z);
    return true;
}

float yz_imu_yaw(YzImu *a, uint32_t now, float dt, float nominal, float cap,
                 float speed, bool translate, bool turn, bool saturated)
{
    if (!a) return nominal;
    if (a->usable && now - a->stamp_ms > MAX_AGE_MS) reject(a);
    /* 回中不产生新动作。主动转向结束后等遥控斜坡回零，再捕获当前航向。 */
    if (!a->usable || !a->wheels_valid || !(dt > 0 && dt <= .012f) ||
        (!turn && (!translate || nominal != 0 || speed < .01f))) {
        yz_imu_release(a);
        return nominal;
    }
    const YzImuMode mode = turn ? YZ_IMU_TURN : YZ_IMU_HOLD;
    if (a->mode != mode || (turn && nominal * a->command_radps <= 0)) {
        yz_imu_release(a);
        a->mode = mode;
    }
    /* 外环给角速度，内环叠加到遥控前馈。驱动或分配饱和时停止同向积分。 */
    if (turn) a->reference_rad = a->heading_rad;
    const float bound = fminf(YZ_YAW_TRIM_RADPS, turn ? .45f * fabsf(nominal) : .90f * speed);
    const float target = nominal + clamp(YZ_HEADING_KP * wrap(a->reference_rad - a->heading_rad), bound);
    const float err = target - a->fused_radps;
    const float base = target - nominal + YZ_YAW_RATE_KP * err;
    const float ceiling = fmaxf(cap, fabsf(nominal));
    const float raw = base + a->integral;
    if ((!saturated && fabsf(raw) < bound && fabsf(nominal + raw) < ceiling)
        || err * a->integral < 0)
        a->integral = clamp(a->integral + YZ_YAW_RATE_KI * err * dt, YZ_YAW_I_MAX_RADPS);
    const float trim = clamp(base + a->integral, bound);
    a->trim_radps = clamp(a->trim_radps + clamp(trim - a->trim_radps, YZ_YAW_SLEW_RADPS2 * dt), bound);
    a->command_radps = clamp(nominal + a->trim_radps, ceiling);
    a->trim_radps = a->command_radps - nominal;
    return a->command_radps;
}
