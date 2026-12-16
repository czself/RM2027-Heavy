#ifndef YZ_DRIVE_SETTINGS_H
#define YZ_DRIVE_SETTINGS_H
#include "motion/yz_motion.h"

/* 读取板端安装表和控制参数。仍须通过 yz_motion_init 才可使用。 */
bool yz_drive_profile(YzConfig *cfg, YzTuning *tune);
#endif
