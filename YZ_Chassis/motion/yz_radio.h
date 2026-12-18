#ifndef YZ_RADIO_H
#define YZ_RADIO_H
#include "ET08.h"

enum { YZ_RADIO_TIMEOUT_MS = 100 };
typedef enum { YZ_UP, YZ_MIDDLE, YZ_DOWN } YzSwitch;

typedef struct {
    bool valid, enabled, proceed;     /* SA 上、SD 上 */
    bool sd_transition;              /* 过渡期间暂停，不算一次下拨 */
    bool keyboard, confirm;          /* 实车键鼠承重确认键，与继续键分开 */
    YzSwitch mode, height;           /* SB、SC */
    bool flat_only;                   /* 独立四轮遥控版固定平地模式 */
    YzSwitch sb_position;             /* 物理 SB 仍参与 SA 过渡码校验 */
    float forward, left, yaw, extend;
    uint32_t stamp_ms, breaks, good, lost, bad;
    uint32_t pauses, stick_events;   /* DMA 一次可收两帧，末帧不能抹去暂停或离中 */
} YzRadio;

static inline bool yz_radio_neutral(const YzRadio *r)
{
    return !r->sd_transition && !r->proceed && !r->confirm &&
           !r->forward && !r->left && !r->yaw && !r->extend;
}

/* 格式错误和 failsafe 立即下线。单个 frame_lost 不刷新时间戳。 */
bool yz_radio_feed(YzRadio *radio, const uint8_t *data, size_t size, uint32_t now);
void yz_radio_offline(YzRadio *radio);
#endif
