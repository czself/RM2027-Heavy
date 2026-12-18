#include "yz_frames.h"
#include "yz_field.h"
#include <string.h>

/* 共用 Master 0 的本车专用计划。双腿试验只向 7、8 发控制命令，
 * 5、6 用独立查询确认仍然失能，不发送大疆组电流。 */
static bool field_frames(YzPreview *plan, const YzDevices *dev, const YzMotion *m)
{
    const YzBatch kind = yz_field_batch(m);
    if (kind == YZ_BATCH_NONE) return true;
    const YzConfig *c = &m->core.cfg;
    const bool pair = yz_pair(c->field.mode);
    YzPreview p = {.serial_master_zero=true}, control = {0};
    if (kind == YZ_BATCH_CONTROL) {
        if (m->core.out.active != (pair ? YZ_LEGS : YZ_ALL) ||
            !yz_preview(&control,dev,&m->core)) return false;
        if (!pair) p.frame[p.count++] = control.frame[0];
    } else if (!pair && (kind==YZ_BATCH_DISABLE || kind==YZ_BATCH_ENABLE)) {
        if (!yz_wheel_frames(&p,dev,c,(const int16_t[WHEEL_COUNT]){0})) return false;
    }
    static const uint8_t order[] = {5,7,6,8};
    for (unsigned j=0; j<4; ++j) {
        unsigned id = order[j];
        if (kind==YZ_BATCH_DISABLE) {
            /* 缺少首台应答时，下拍换起始轴，不让其余电机长期等候。 */
            id = pair ? 7+(j+m->field.stop_round)%2 : order[(j+m->field.stop_round)%4];
            if (pair && j>=2) break;
        }
        YzFrame *f = &p.frame[p.count++];
        if (kind==YZ_BATCH_REG || kind==YZ_BATCH_OFF_POLL || kind==YZ_BATCH_ON_POLL ||
            kind==YZ_BATCH_STOP_POLL || (pair && id<7)) {
            const bool reg = kind==YZ_BATCH_REG;
            *f=(YzFrame){.bus=1,.dlc=reg ? 4 : 8,.id=0x7ff,
                .data={id,0,reg ? 0x33 : 0xcc,reg ? yz_field_rid(m->field.check_step) : 0}};
        } else if (kind==YZ_BATCH_CONTROL) {
            *f=control.frame[pair ? id-7 : j+1];
            if (f->id!=id) return false;
        } else {
            if (!yz_dm_header(f,dev,c,(id-5)%2,id>=7) || f->id!=id) return false;
            memset(f->data,0xff,7);
            f->data[7] = kind==YZ_BATCH_ENABLE ? 0xfc : 0xfd;
        }
    }
    *plan = p;
    return true;
}

bool yz_motion_frames(YzPreview *plan, const YzDevices *dev, const YzMotion *m)
{
    if (!plan) return false;
    *plan = (YzPreview){0};
    if (!m || !dev || m->reason == YZ_CONFIG) return false;
    const YzChassis *c = &m->core;
    if (c->cfg.field.mode) return field_frames(plan,dev,m);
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
