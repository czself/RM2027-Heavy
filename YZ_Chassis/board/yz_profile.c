#include "yz_profile.h"
#include "stm32f4xx_hal.h"

#include "yz_calibration.h"

bool yz_board_profile(YzConfig *cfg)
{
    if (!yz_config_defaults(cfg)) return false;
    /* 轮位和 ID 由本车接线确定。方向、总线与标定开关集中在 yz_calibration.h。 */
    cfg->wheel[WHEEL_FRONT_RIGHT] = (YzMotor){YZ_WHEEL_BUS, 1, YZ_FR_SIGN};
    cfg->wheel[WHEEL_FRONT_LEFT]  = (YzMotor){YZ_WHEEL_BUS, 2, YZ_FL_SIGN};
    cfg->wheel[WHEEL_REAR_LEFT]   = (YzMotor){YZ_WHEEL_BUS, 3, YZ_RL_SIGN};
    cfg->wheel[WHEEL_REAR_RIGHT]  = (YzMotor){YZ_WHEEL_BUS, 4, YZ_RR_SIGN};
    cfg->max_rotor_rpm = 3000;
    cfg->wheel_pi = (Chassis_SpeedControl_InitTypeDef){
        .Kp = YZ_WHEEL_SPEED_KP, .Ki = YZ_WHEEL_SPEED_KI,
        .CurrentLimit = 3000, .IntegralLimit = YZ_WHEEL_I_LIMIT,
        .TargetDeadbandRPM = 2, .Optimization = {.AntiWindup = PID_ANTI_WINDUP_CONDITIONAL,
            .BackCalculationGain = 6.0f}};
    cfg->track[YZ_LEFT] = (YzDm)YZ_TRACK_LEFT;
    cfg->track[YZ_RIGHT] = (YzDm)YZ_TRACK_RIGHT;
    cfg->leg[YZ_LEFT] = (YzLeg)YZ_LEG_LEFT;
    cfg->leg[YZ_RIGHT] = (YzLeg)YZ_LEG_RIGHT;
    cfg->dm = (YzDmControl){.track_mode = YZ_TRACK_MODE, .leg_mode = YZ_LEG_MODE,
        .track_kd = YZ_TRACK_KD, .leg_kp = YZ_LEG_KP, .leg_kd = YZ_LEG_KD,
        .serial_master_zero = YZ_ZERO_MASTER_VERIFIED};
    cfg->max_track_radps = YZ_TRACK_MAX_RADPS;
    cfg->leg_rate_radps = YZ_LEG_RATE_RADPS;
    if (YZ_WHEELS_VERIFIED) cfg->groups = YZ_WHEELS;
    if (YZ_STEP_VERIFIED) cfg->groups = YZ_ALL;
    return true;
}

static volatile YzCommand pending;
static volatile bool unread;

bool yz_board_submit(const YzCommand *cmd)
{
    if (!cmd) return false;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const bool accept = !unread || cmd->estop || (!pending.estop && pending.groups);
    if (accept) {
        pending = *cmd;
        unread = true;
    }
    __set_PRIMASK(mask);
    return accept;
}

bool yz_board_input(YzCommand *cmd)
{
    if (!cmd) return false;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const bool ready = unread;
    if (ready) {
        *cmd = pending;
        unread = false;
    }
    __set_PRIMASK(mask);
    return ready;
}
