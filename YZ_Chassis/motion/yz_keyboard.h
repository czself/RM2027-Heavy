#ifndef YZ_KEYBOARD_H
#define YZ_KEYBOARD_H
#include "yz_motion.h"

/* 单次对齐的 SWD 32 位写入。低 12 位按键，12..14 档位，15 人工确认，
 * 16..23 有符号鼠标水平增量，24..31 帧序号。 */
enum {
    YK_W = 1, YK_S = 2, YK_A = 4, YK_D = 8, YK_SHIFT = 16, YK_CTRL = 32,
    YK_Q = 64, YK_E = 128, YK_R = 256, YK_F = 512, YK_SPACE = 1024, YK_ARM = 2048,
    YK_CONFIRM = 32768
};

/* 保持 200 mm 原有编码。旧版的 2、3 禁用，不能解释为更高的台阶。 */
enum { YK_DRIVE = 0, YK_MANUAL = 1, YK_STEP_200 = 4 };

static inline bool yz_keyboard_profile_valid(unsigned profile)
{
    return profile == YK_DRIVE || profile == YK_MANUAL || profile == YK_STEP_200;
}

typedef struct {
    uint32_t last;
    YzRadio rc;
} YzKeyboard;

void yz_keyboard_sample(YzKeyboard *k, uint32_t word, uint32_t now, bool wheels_only);
uint32_t yz_keyboard_status(const YzKeyboard *k, const YzMotion *motion);
#endif
