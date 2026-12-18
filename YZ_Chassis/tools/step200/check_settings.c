/* 本机编译板端原始配置。只检查初始化、帧计划和 CAD 逆解，无控制循环。 */
#include "board/drive/yz_settings.h"
#include "board/drive/yz_link.h"
#include "board/yz_calibration.h"
#include "motion/yz_field.h"
#include <stdio.h>
#include <stdlib.h>

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *bus, CAN_TxHeaderTypeDef *h,
                                      const uint8_t *d, uint32_t *mailbox)
{
    (void)bus; (void)h; (void)d; (void)mailbox; abort();
}

int main(void)
{
    YzConfig cfg;
    YzTuning t;
    YzMotion m;
    YzPreview p;
    YzDevices dev={0};
    if (!yz_drive_profile(&cfg,&t)) return 2;
    const YzFieldLimits *f=&cfg.field;
    const YzFieldMode want=YZ_PAIR_TRIAL==1 ? YZ_PAIR_FREE : YZ_PAIR_TRIAL==2 ? YZ_PAIR_LOAD :
                           YZ_PAIR_TRIAL==3 ? YZ_PAIR_UP_FIRST : YZ_STEP_200;
    if (f->mode!=want) return 3;
    const bool enabled=yz_motion_init(&m,&cfg,&t);
    const bool frames=yz_motion_frames(&p,&dev,&m);
    float pitch,high,guide;
    if (!yz_guide_pitch(cfg.geometry.WheelRadiusM,&pitch) ||
        !yz_crank_for_height(.2f,0,&high) || !yz_crank_for_height(.2f,pitch,&guide)) return 4;
    printf("{\"mode\":%d,\"profile_valid\":%s,\"startup_frames\":%u,"
           "\"reason\":%d,\"cad_raised_rad\":%.7f,\"cad_guide_rad\":%.7f,"
           "\"home_tol_rad\":%.7f,"
           "\"cutoff\":%d,\"catch\":%d,\"single_axes\":%d,\"sync\":%d,"
           "\"load\":%d,\"support\":%d,\"wheels\":%d,\"step\":%d,\"master0\":%d,"
           "\"watchdog\":[%u,%u,%u,%u],\"track_signs\":[%d,%d],\"power_calibrated\":%d}\n",
           want,enabled?"true":"false",p.count,m.reason,high,guide,YZ_FIELD_HOME_TOL_RAD,
           f->independent_cutoff,f->catch_checked,f->single_axes_checked,f->sync_checked,
           f->load_checked,f->support_checked,YZ_WHEELS_VERIFIED,YZ_STEP_VERIFIED,
           YZ_ZERO_MASTER_VERIFIED,f->watchdog[0],f->watchdog[1],f->watchdog[2],f->watchdog[3],
           cfg.track[0].motor.sign,cfg.track[1].motor.sign,yz_power_valid(&t.wheel_power));
    if (p.count || m.core.out.active || yz_field_batch(&m)!=YZ_BATCH_NONE) return 5;
    if (!enabled && (frames || m.reason!=YZ_CONFIG || m.stage!=YZ_LOCKED)) return 6;
    if (enabled && (!f->independent_cutoff || !f->catch_checked || !f->single_axes_checked ||
                    !YZ_ZERO_MASTER_VERIFIED || (!YZ_PAIR_TRIAL && !YZ_STEP_VERIFIED))) return 7;
    return 0;
}
