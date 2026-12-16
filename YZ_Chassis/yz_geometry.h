#ifndef YZ_GEOMETRY_H
#define YZ_GEOMETRY_H

#include "MecanumWheel.h"

/* 名义几何。长度单位 m，角度 rad，实车有效半径可在初始化时覆盖。 */
#define YZ_WHEEL_RADIUS_M     0.07625f
#define YZ_TRACK_WIDTH_M      0.545f
#define YZ_GUIDE_BEHIND_M     0.2465f
#define YZ_GUIDE_DROP_M       0.047417119f
#define YZ_GUIDE_RADIUS_M     0.020f
#define YZ_MAX_STEP_M         0.200f
#define YZ_P19_REDUCTION      (3591.0f / 187.0f)
#define YZ_RADPS_TO_RPM       9.549296586f

typedef struct { float x, z; } YzPoint;
typedef struct {
    YzPoint crank;    /* B */
    YzPoint coupler;  /* C */
    YzPoint axle;     /* E */
} YzLegPose;

/* 原点 A 为曲柄支点，x 朝车头，z 向上。q 为 AB 相对 +x 的角度，
 * 不是编码器读数。仅求 CAD 所在的四连杆支路，不替代机械限位。 */
bool yz_leg_pose(float q, YzLegPose *pose);
bool yz_flat_geometry(MecanumWheel_InitTypeDef *geometry, float *crank_rad);

/* h 为前后轮轴竖直高差。仰头时 pitch > 0。只用原动画覆盖的单调支路。 */
bool yz_crank_for_height(float h, float pitch, float *crank_rad);
bool yz_guide_pitch(float wheel_radius, float *pitch);
bool yz_axle_delta(float crank_rad, float pitch, YzPoint *front_minus_rear);

/* 从同一侧观察两轴。P045 → P046 外啮合，正反向的符号只在此处处理。 */
static inline float yz_track_motor_radps(float pulley_radps)
{
    return -(70.0f / 35.0f) * pulley_radps;
}
#endif
