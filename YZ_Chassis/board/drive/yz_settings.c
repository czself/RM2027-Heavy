#include "yz_settings.h"
#include "board/yz_calibration.h"
#include "board/yz_profile.h"
#include "board/yz_field_calibration.h"

bool yz_drive_profile(YzConfig *cfg, YzTuning *tune)
{
    if (!cfg || !tune || !yz_board_profile(cfg)) return false;
    cfg->max_rotor_rpm = YZ_RPM_MAX;
    cfg->wheel_pi.CurrentLimit = YZ_DRIVE_CURRENT;
    cfg->loops = (YzCascadeTune){.enabled = true,
        .wheel = YZ_WHEEL_LOOPS, .track = YZ_TRACK_LOOPS,
        .track_wrap_rad = YZ_TRACK_WRAP_RAD, .leg_kp = YZ_LEG_ANGLE_KP};
    *tune = yz_tuning_defaults();
    tune->speed_mps = YZ_DRIVE_MPS;
    tune->yaw_radps = YZ_DRIVE_RADPS;
    tune->accel_mps2 = YZ_DRIVE_ACCEL_MPS2;
    tune->yaw_accel_radps2 = YZ_DRIVE_ACCEL_RADPS2;
    tune->wheel_power.idle_w = YZ_WHEEL_IDLE_W;
    tune->wheel_power.motion_w = YZ_WHEEL_MOTION_W;
    tune->wheel_power.copper_w = YZ_WHEEL_COPPER_W;
    tune->home_rad = YZ_HOME_RAD;
    tune->transfer_m = YZ_TRANSFER_M;
    tune->contact_nm = YZ_CONTACT_NM;
    tune->release_nm = YZ_RELEASE_NM;
    tune->leg_lag_rad = YZ_LEG_LAG_RAD;
    tune->track_lag_radps = YZ_TRACK_LAG_RADPS;
    tune->lag_ms = YZ_LAG_MS;
#if !YZ_STANDALONE_WHEELS
    /* 上阶试验镜像固定 200 mm。整车核验缺失时不降级为另一个
     * 可以出力的四轮档。平地驾驶有独立的 STANDALONE 目标。 */
#if defined(YZ_DRIVE_BOARD)
    const bool field_image=true;
#else
    const bool field_image=false;
#endif
    if (field_image || YZ_PAIR_TRIAL || cfg->groups==YZ_ALL) {
        cfg->field = (YzFieldLimits)YZ_FIELD_LIMITS;
        tune->skew_rad = YZ_FIELD_SKEW_RAD;
        if (YZ_PAIR_TRIAL) {
            cfg->field.mode = YZ_PAIR_TRIAL==1 ? YZ_PAIR_FREE :
                              YZ_PAIR_TRIAL==2 ? YZ_PAIR_LOAD : YZ_PAIR_UP_FIRST;
            if (YZ_PAIR_TRIAL==3) cfg->field.return_margin_rad=YZ_PAIR_UP_RETURN_MARGIN_RAD;
            cfg->groups = YZ_WHEELS | YZ_LEGS; /* 轮组仅接收 */
        } else {
            cfg->field.mode = YZ_STEP_200;
            tune->crawl_mps = YZ_FIELD_CRAWL_MPS;
            tune->crawl_accel_mps2 = YZ_FIELD_ACCEL_MPS2;
            tune->pulley_radps = YZ_FIELD_PULLEY_RADPS;
        }
    }
#endif
#if YZ_STANDALONE_WHEELS
    /* 与整车标定和仿真配置隔离。只允许已实际核对的四轮接线。 */
    static const int8_t sign[WHEEL_COUNT] = {-1, 1, 1, -1};
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
        if (cfg->wheel[i].bus != 1 || cfg->wheel[i].id != i + 1 ||
            cfg->wheel[i].sign != sign[i]) return false;
    cfg->groups = YZ_WHEELS;
    cfg->wheel_current_only = true;
#if !YZ_DAP_KEYBOARD
    cfg->sc_speed = true;
    cfg->max_rotor_rpm = YZ_FAST_RPM;
#endif
    tune->wheel_power = (YzPowerModel){0};
#endif
    return true;
}
