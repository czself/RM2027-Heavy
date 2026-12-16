#include "yz_geometry.h"
#include <math.h>
#include <stddef.h>

/* 图纸 P040 为 A，两个 P059 为 B/C，P038 为 D，后轮 P007 为 E。
 * AD 与前轮心 F 均用机架坐标。具体尺寸来源见 README。 */
static const YzPoint D = {-0.210f, 0.015f};
static const YzPoint F = { 0.200f,-0.120f};
static const float AB = 0.099f, BC = 0.096949853f;
static const float CD = 0.206f, CE = 0.198789292f;

bool yz_leg_pose(float q, YzLegPose *pose)
{
    if (!pose || !isfinite(q)) return false;
    const YzPoint b = {AB * cosf(q), AB * sinf(q)};
    const float dx = D.x - b.x, dz = D.z - b.z;
    const float d = sqrtf(dx * dx + dz * dz);
    /* 两圆相切处也不能据此判定连杆运动方向。 */
    if (!(d > CD - BC && d < CD + BC)) return false;
    const float along = (BC * BC + d * d - CD * CD) / (2.0f * d);
    const float h2 = BC * BC - along * along;
    if (!(h2 > 0.0f)) return false;
    const float h = sqrtf(h2);
    const float ux = (along * dx - h * dz) / d;
    const float uz = (along * dz + h * dx) / d;
    const YzPoint c = {b.x + ux, b.z + uz};
    /* CE 相对 BC 旋转 +15°，两个后腿使用相同的车体坐标。 */
    const float cs = 0.9659258263f, sn = 0.2588190451f;
    const YzPoint e = {
        c.x + (CE / BC) * (cs * ux - sn * uz),
        c.z + (CE / BC) * (sn * ux + cs * uz)
    };
    *pose = (YzLegPose){b, c, e};
    return true;
}

bool yz_axle_delta(float q, float pitch, YzPoint *delta)
{
    YzLegPose p;
    if (!delta || !isfinite(pitch) || !yz_leg_pose(q, &p)) return false;
    const float x = F.x - p.axle.x, z = F.z - p.axle.z;
    const float cs = cosf(pitch), sn = sinf(pitch);
    *delta = (YzPoint){x * cs - z * sn, x * sn + z * cs};
    return true;
}

bool yz_crank_for_height(float h, float pitch, float *crank_rad)
{
    /* 仅初始化时逆解。动画范围 -104.888° 到 -37.156°，避开远端另一根。 */
    float lo = -1.8305f, hi = -0.6486f;
    YzPoint a, b, d;
    if (!crank_rad || !isfinite(h) || h < -0.008f || h > YZ_MAX_STEP_M ||
        !(pitch >= 0.0f && pitch < 0.10f) ||
        !yz_axle_delta(lo, pitch, &a) || !yz_axle_delta(hi, pitch, &b) ||
        a.z < h || b.z > h) return false;
    for (unsigned i = 0; i < 23; ++i) {
        float q = (lo + hi) * 0.5f;
        if (!yz_axle_delta(q, pitch, &d)) return false;
        if (d.z > h) lo = q;
        else hi = q;
    }
    const float q = (lo + hi) * 0.5f;
    if (!yz_axle_delta(q, pitch, &d) || fabsf(d.z - h) > 1e-6f) return false;
    *crank_rad = q;
    return true;
}

bool yz_guide_pitch(float radius, float *pitch)
{
    /* P088 底面和前麦轮底面同高。该条件只表示几何相切，不能证明承重。 */
    const float gap = radius - YZ_GUIDE_RADIUS_M;
    const float arm = hypotf(YZ_GUIDE_BEHIND_M, YZ_GUIDE_DROP_M);
    if (!pitch || !(gap >= YZ_GUIDE_DROP_M && gap < arm)) return false;
    const float phi = asinf(gap / arm) - atan2f(YZ_GUIDE_DROP_M, YZ_GUIDE_BEHIND_M);
    if (!(phi >= 0 && phi < 0.10f)) return false;
    *pitch = phi;
    return true;
}

bool yz_flat_geometry(MecanumWheel_InitTypeDef *geometry, float *crank_rad)
{
    float q;
    YzPoint d;
    if (!geometry || !yz_crank_for_height(0, 0, &q) || !yz_axle_delta(q, 0, &d)) return false;
    *geometry = (MecanumWheel_InitTypeDef){
        .WheelRadiusM = YZ_WHEEL_RADIUS_M, .TrackWidthM = YZ_TRACK_WIDTH_M,
        .WheelbaseM = d.x
    };
    if (crank_rad) *crank_rad = q;
    return true;
}
