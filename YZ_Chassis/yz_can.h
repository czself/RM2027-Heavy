#ifndef YZ_CAN_H
#define YZ_CAN_H

#include "yz_chassis.h"

/* 标准 CAN 数据帧。板级入口另行过滤远程帧和扩展帧。 */
typedef struct {
    uint8_t bus, dlc;
    uint16_t id;
    uint8_t data[8];
} YzFrame;

/* 仅在初始化检查，包含发往驱动器的 ID 与反馈 ID 之间的冲突。 */
bool yz_can_validate(const YzConfig *cfg);
/* 监听时分辨共享 Master ID 的达妙反馈候选。返回 0 表示其他帧。 */
uint8_t yz_observed_dm(const YzConfig *cfg, const YzFrame *frame);
bool yz_receive(const YzChassis *chassis, YzFeedback *feedback,
                const YzFrame *frame, uint32_t now_ms);
#endif
