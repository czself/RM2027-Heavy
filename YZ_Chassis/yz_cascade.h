#ifndef YZ_CASCADE_H
#define YZ_CASCADE_H

#include <stdbool.h>
#include <stdint.h>

enum { YZ_COUNTS = 8192, YZ_PHASE_MAX_AGE_MS = 8 };

/* 一帧只含转子单圈读数。逐帧展开，计数按无符号模 2^32 累加。
 * 断档时改变 epoch，滚动中的控制器不能把新段误接到旧目标。 */
typedef struct {
    uint32_t counts, epoch;
    uint16_t raw;
    bool valid;
} YzEncoder;

/* 全部在减速器输出轴上计算，单位 rad、rad/s。kp 的单位是 1/s。 */
typedef struct {
    float kp, trim_radps;
} YzPhaseTune;

typedef struct {
    float angle_error, nominal, request, measured;
    float expected_travel, actual_travel; /* 同方向时间窗内的净角位移 */
    float last_angle;
    uint32_t counts, epoch, stamp, blocked_ms;
    bool active, reanchor;
    bool drive_wheel, stalled; /* 低速四轮独立驾驶策略，持续不跟随标记 */
    bool weak, resting, loaded;
    uint32_t loaded_ms; /* 同方向停滞期间持续出力的时间 */
} YzAxis;

void yz_count_rotor(YzEncoder *e, unsigned raw, uint32_t gap_ms, float rpm_bound);
bool yz_phase_valid(YzPhaseTune tune, float rate_limit);
bool yz_follow_rotation(YzAxis *axis, YzPhaseTune tune, float limit,
                        float nominal, float measured, float delta_rad, uint32_t stamp);
bool yz_count_delta(uint32_t now, uint32_t before, float reduction, float *delta);
bool yz_track_delta(float now, float before, float wrap, float vmax, uint32_t dt, float *delta);
#endif
