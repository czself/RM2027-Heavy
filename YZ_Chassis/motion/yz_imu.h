#ifndef YZ_IMU_H
#define YZ_IMU_H

#include <stdbool.h>
#include <stdint.h>

/* 所有向量在同一颗 BMI088 的右手坐标系中。静止时加计沿上向读 +1 g。 */
typedef struct { float x, y, z; } YzVec3;
typedef struct {
    YzVec3 accel_g, gyro_radps;
    uint32_t stamp_ms;
} YzImuSample;

typedef enum {
    YZ_IMU_OFF, YZ_IMU_ZEROING, YZ_IMU_SETTLING, YZ_IMU_READY,
    YZ_IMU_HOLD, YZ_IMU_TURN, YZ_IMU_DEGRADED
} YzImuMode;

typedef struct {
    YzVec3 up, vertical, bias, mean_a, mean_w;
    float heading_rad, tilt_rad, gyro_radps, wheel_radps, fused_radps, gap_radps;
    float reference_rad, integral, trim_radps, command_radps, wheel_weight;
    uint32_t stamp_ms, good, rejected, recoveries, conflicts, zero_count, streak;
    YzImuMode mode;
    bool calibrated, usable, have_sample, wheels_valid;
} YzImu;

/* 每个控制周期一次。传 NULL 表示本周期缺样，轮速不可用时传 NAN。 */
void yz_imu_feed(YzImu *imu, const YzImuSample *sample, uint32_t now,
                 bool allow_zero, float wheel_radps);
void yz_imu_release(YzImu *imu);
/* forward 在传感器坐标系中。车头抬起 pitch 为正，左侧抬起 roll 为正。 */
bool yz_imu_angles(const YzImu *imu, YzVec3 forward, float *pitch, float *roll);
float yz_imu_yaw(YzImu *imu, uint32_t now, float dt, float nominal, float cap,
                 float speed_mps, bool translate, bool turn, bool saturated);
#endif
