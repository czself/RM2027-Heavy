#include "yz_radio.h"
#include <math.h>

/* 本车 ET08 + RF206S 的两次实测均为前推、左推正值。保留步兵原始解包器。 */
static float axis(int raw)
{
    const float v = (float)raw;
    const float mag = fminf(1, fmaxf(0, (fabsf(v) - 100) / 560));
    return copysignf(mag, v);
}

void yz_radio_offline(YzRadio *r)
{
    if (!r) return;
    r->valid = r->enabled = r->proceed = r->sd_transition = r->confirm = false;
    r->forward = r->left = r->yaw = r->extend = 0;
    ++r->breaks;
}

/* 本机两档开关拨动时，组合通道会在中间值停留数帧。仅容忍与上一档相符
 * 的过渡，不刷新有效时间、不产生新的启用或确认。SA 离开上位立即断开。 */
static bool switching(YzRadio *r, const ET08_StateTypeDef *raw, uint32_t now)
{
    static const uint16_t middle[] = {1224, 1024, 823};
    const YzSwitch sb = r->flat_only ? r->sb_position : r->mode;
    if (!r->valid || now - r->stamp_ms >= YZ_RADIO_TIMEOUT_MS ||
        (unsigned)sb > YZ_DOWN || (unsigned)r->height > YZ_DOWN) return false;
    if (raw->Raw[4] == middle[sb] && raw->SdSc == r->height + 3u &&
        !r->enabled && yz_radio_neutral(r) &&
        !axis(raw->LeftY) && !axis(raw->LeftX) && !axis(raw->RightX) && !axis(raw->RightY))
        return true;
    if (raw->Raw[5] == middle[r->height] && raw->SaSb == sb + (r->enabled ? 0u : 3u)) {
        if (r->proceed) ++r->pauses;
        if (axis(raw->LeftY) || axis(raw->LeftX) || axis(raw->RightX) || axis(raw->RightY))
            ++r->stick_events;
        r->sd_transition = true;
        r->proceed = false;
        return true;
    }
    return false;
}

bool yz_radio_feed(YzRadio *r, const uint8_t *data, size_t size, uint32_t now)
{
    ET08_StateTypeDef raw;
    if (!r) return false;
    if (!ET08_Decode(data, size, &raw)) {
        ++r->bad;
        yz_radio_offline(r);
        return false;
    }
    if (raw.Failsafe) {
        yz_radio_offline(r);
        return false;
    }
    if (raw.FrameLost) {
        ++r->lost;
        return false;
    }
    if (raw.SaSb > 5 || raw.SdSc > 5) {
        if (switching(r, &raw, now)) return false;
        ++r->bad;
        yz_radio_offline(r);
        return false;
    }
    r->sb_position = (YzSwitch)(raw.SaSb % 3);
    const YzSwitch mode = r->flat_only ? YZ_DOWN : r->sb_position;
    const YzSwitch height = (YzSwitch)(raw.SdSc % 3);
    const bool enabled = raw.SaSb < 3;
    const bool rising = enabled && !r->enabled;
    /* 同一次 DMA 中先停后启、掉线后恢复或带电切模式，不能覆盖掉停机事件。 */
    if (r->valid && (now - r->stamp_ms >= YZ_RADIO_TIMEOUT_MS ||
        (r->enabled && (!enabled || mode != r->mode ||
                         (mode == YZ_UP && height != r->height))))) ++r->breaks;
    if (r->valid && r->proceed && raw.SdSc >= 3) ++r->pauses;
    r->enabled = enabled;
    r->proceed = raw.SdSc < 3;
    r->sd_transition = false;
    r->mode = mode;
    r->height = height;
    r->forward = axis(raw.LeftY);
    r->left = axis(raw.LeftX);
    r->yaw = axis(raw.RightX);
    r->extend = axis(raw.RightY);
    if (r->forward || r->left || r->yaw || r->extend) ++r->stick_events;
    /* 一次 DMA 可包含两帧。首帧带杆或 SD 上位解锁时，末帧回中也不能放行。 */
    if (rising && !yz_radio_neutral(r)) ++r->breaks;
    r->stamp_ms = now;
    r->valid = true;
    ++r->good;
    return true;
}
