#include "axis.h"
#include "preflight.h"
#include "board/yz_axis_calibration.h"
#include <stddef.h>

#if defined(YZ_DM_STOP_PROBE) || defined(DM_ALLOW_ID) || !defined(YZ_SINGLE_AXIS)
#error "Dedicated one-axis entry required"
#endif
_Static_assert(YZ_DM_CAPTURE>=5 && YZ_DM_CAPTURE<=8, "target ID");
_Static_assert(YZ_DM_DIRECTION==1 || YZ_DM_DIRECTION==-1, "direction");
_Static_assert(sizeof(AxisSetup)==60 && offsetof(AxisSetup,limits.direction)==40, "axis config ABI");
#define JOIN_ID(n) YZ_AXIS_##n
#define PROFILE(n) JOIN_ID(n)
const AxisSetup yz_axis_setup=PROFILE(YZ_DM_CAPTURE);

void dm_capture(void (*service)(void), uint32_t wheel_epoch)
{
    /* 即使清单失败，也写本轮锁定原因，不能留下上一轮结果。 */
    dm_axis_run(inventory(wheel_epoch) ? &yz_axis_setup : NULL,service,wheel_epoch);
}
