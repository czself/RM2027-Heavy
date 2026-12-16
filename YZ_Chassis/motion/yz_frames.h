#ifndef YZ_FRAMES_H
#define YZ_FRAMES_H
#include "board/yz_port.h"
#include "yz_motion.h"

/* 未标定或配置无效时禁止发帧。停车时 C620 电流归零，达妙失能。 */
bool yz_motion_frames(YzPreview *plan, const YzDevices *dev, const YzMotion *m);
#endif
