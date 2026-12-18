#ifndef YZ_DM_WINDOW_H
#define YZ_DM_WINDOW_H

#include <stdint.h>
#include <stdbool.h>

/* 本车四台达妙固定 ±12.5 rad。先还原总线 16 位位置码，避免两种
 * 浮点解包公式在一个码宽的边界上给出不同结论。跨量程跳变也作废。 */
typedef struct { uint16_t low, high; } YzDmWindow;

static inline bool yz_dm_quiet_position(YzDmWindow *w, float position, bool first)
{
    if (!(position >= -12.5f && position <= 12.5f)) return false;
    const uint16_t code = (uint16_t)((position + 12.5f) * (65535.f / 25.f) + .5f);
    if (first || code < w->low) w->low = code;
    if (first || code > w->high) w->high = code;
    return w->high - w->low <= 1;
}

#endif
