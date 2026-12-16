#include "yz_frames.h"
#include <string.h>

bool yz_motion_frames(YzPreview *plan, const YzDevices *dev, const YzMotion *m)
{
    if (!plan) return false;
    *plan = (YzPreview){0};
    if (!m || !dev || m->reason == YZ_CONFIG) return false;
    const YzChassis *c = &m->core;
    if (c->state == YZ_RUNNING) return yz_preview(plan, dev, c);
    YzPreview off = {0};
    const int16_t zero[WHEEL_COUNT] = {0};
    if (!yz_wheel_frames(&off, dev, &c->cfg, zero)) return false;
    if (c->cfg.groups == YZ_ALL) {
        off.serial_master_zero = m->stage == YZ_STARTING && c->cfg.dm.serial_master_zero;
        for (unsigned i = 0; i < YZ_SIDES; ++i) {
            for (unsigned leg = 0; leg < 2; ++leg) {
                YzFrame *frame = &off.frame[off.count++];
                if (!yz_dm_header(frame, dev, &c->cfg, i, leg)) return false;
                memset(frame->data, 0xff, 7);
                frame->data[7] = m->stage == YZ_STARTING ? 0xfc : 0xfd;
            }
        }
    }
    *plan = off;
    return true;
}
