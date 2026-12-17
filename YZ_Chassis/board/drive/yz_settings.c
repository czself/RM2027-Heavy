#include "yz_settings.h"
#include "board/yz_calibration.h"
#include "board/yz_profile.h"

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
