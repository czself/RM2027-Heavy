#include "yz_keyboard.h"
#include <math.h>

static int axis(uint32_t keys, unsigned pos, unsigned neg)
{
    return !!(keys & pos) - !!(keys & neg);
}

void yz_keyboard_sample(YzKeyboard *k, uint32_t word, uint32_t now, bool wheels_only)
{
    YzRadio *r = &k->rc;
    if (r->valid && now - r->stamp_ms >= YZ_RADIO_TIMEOUT_MS)
        yz_radio_offline(r);
    if (word == k->last) {
        /* 等不到下一帧时，不能把一次鼠标移动当作持续转向。 */
        if (now - r->stamp_ms >= 32 && !(word & (YK_Q | YK_E))) r->yaw = 0;
        return;
    }
    const uint8_t next = (uint8_t)((k->last >> 24) + 1);
    k->last = word;
    const bool arm = word & YK_ARM;
    const bool confirm = word & YK_CONFIRM;
    const unsigned profile = (word >> 12) & 7;
    const YzSwitch mode = profile == YK_STEP_200 ? YZ_UP :
                          profile == YK_MANUAL ? YZ_MIDDLE : YZ_DOWN;
    const YzSwitch height = profile == YK_STEP_200 ? YZ_UP : YZ_DOWN;
    const unsigned keys = word & (YK_ARM - 1);
    const int dx = (int)((word >> 16) & 255) - ((word & 0x800000) ? 256 : 0);
    /* 只允许关停帧重新同步。重放、丢序、带键解锁、带电换档均锁停。 */
    if ((confirm && (!arm || !r->enabled || profile==YK_DRIVE)) ||
        !yz_keyboard_profile_valid(profile) ||
        (wheels_only && profile != YK_DRIVE) ||
        (!arm && (keys || dx)) ||
        (arm && (!r->valid || (word >> 24) != next || mode != r->mode ||
                 height != r->height || (!r->enabled && (keys || dx))))) {
        ++r->bad;
        yz_radio_offline(r);
        return;
    }
    const bool held = keys & YK_SPACE;
    if (r->enabled && !arm) ++r->breaks;
    if (r->proceed && !held) ++r->pauses;
    r->valid = true;
    r->keyboard = true;
    r->confirm = confirm;
    r->enabled = arm;
    r->mode = mode;
    r->height = height;
    r->proceed = held;
    r->stamp_ms = now;
    ++r->good;
    const float scale = (keys & YK_CTRL) ? .3f : (keys & YK_SHIFT) ? 1.f : .6f;
    const int f = axis(keys, YK_W, YK_S), l = axis(keys, YK_A, YK_D);
    const float gain = f && l ? scale * .70710678f : scale;
    const float turn = (keys & (YK_Q | YK_E)) ? axis(keys, YK_Q, YK_E) :
                       fmaxf(-1, fminf(1, -dx / 32.f));
    r->forward = held ? gain * f : 0;
    r->left = held ? gain * l : 0;
    r->yaw = held ? scale * turn : 0;
    r->extend = held && mode == YZ_MIDDLE ? scale * axis(keys, YK_R, YK_F) : 0;
    /* 包括互相抵消的方向键，不能在启动或承重确认时冒充中立。 */
    if ((keys & ~(YK_SHIFT | YK_CTRL | YK_SPACE)) || dx) ++r->stick_events;
}

uint32_t yz_keyboard_status(const YzKeyboard *k, const YzMotion *m)
{
    return (k->last & 0xff000000u) | ((uint32_t)m->missing_wheels << 16) |
           ((uint32_t)m->field.confirm_armed << 22) | ((uint32_t)m->paused << 23) |
           ((uint32_t)m->reason << 8) | (uint32_t)m->stage;
}
