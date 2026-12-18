#ifndef YZ_DRIVE_SETTINGS_H
#define YZ_DRIVE_SETTINGS_H
#include "motion/yz_motion.h"
#ifndef YZ_PAIR_TRIAL
#define YZ_PAIR_TRIAL 0
#endif
#if YZ_PAIR_TRIAL < 0 || YZ_PAIR_TRIAL > 3 || (YZ_PAIR_TRIAL && YZ_STANDALONE_WHEELS)
#error "Invalid field test selection"
#endif

/* 读取板端安装表和控制参数。仍须通过 yz_motion_init 才可使用。 */
bool yz_drive_profile(YzConfig *cfg, YzTuning *tune);
#endif
