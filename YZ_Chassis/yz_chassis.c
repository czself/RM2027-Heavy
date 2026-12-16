#include "yz_chassis.h"
#include "yz_can.h"
#include <math.h>
#include <stddef.h>

static bool positive(float v) { return isfinite(v) && v > 0.0f; }

bool yz_config_defaults(YzConfig *cfg)
{
    if (!cfg) return false;
    /* 时间预算是框架初值。接线、方向、限位和电流环参数均不从别的车型继承。 */
    *cfg = (YzConfig){.wheel_reduction = YZ_P19_REDUCTION,
        .dm = {.track_mode = DM_MODE_VELOCITY, .leg_mode = DM_MODE_POSITION_VELOCITY},
        .command_ms = 100, .feedback_ms = 30, .max_step_ms = 10};
    return yz_flat_geometry(&cfg->geometry, NULL);
}

static bool valid_leg(const YzLeg *l, float rate)
{
    YzLegPose p;
    float span = l->max_rad - l->min_rad;
    if (!positive(rate) || rate > l->dm.range.VelocityMaxRadps ||
        !isfinite(l->zero_rad) || !positive(span) ||
        l->min_rad < -3.141593f || l->max_rad >= 0.0f) return false;
    const float a = l->zero_rad + l->dm.motor.sign * l->min_rad;
    const float b = l->zero_rad + l->dm.motor.sign * l->max_rad;
    return fmaxf(fabsf(a), fabsf(b)) <= l->dm.range.PositionMaxRad &&
           yz_leg_pose(l->min_rad, &p) && yz_leg_pose(l->max_rad, &p);
}

YzState yz_init(YzChassis *c, const YzConfig *cfg)
{
    if (!c) return YZ_INVALID_CONFIG;
    /* 允许用 &c->cfg 重新初始化。失败不得保留上一次输出。 */
    const YzConfig copy = cfg ? *cfg : (YzConfig){0};
    *c = (YzChassis){.cfg = copy, .state = YZ_INVALID_CONFIG};
    if (!cfg) return c->state;
    cfg = &c->cfg;
    if (!cfg->groups) return c->state = YZ_UNCONFIGURED;
    if (!yz_can_validate(cfg) ||
        !cfg->max_step_ms || cfg->max_step_ms > cfg->command_ms ||
        cfg->max_step_ms > cfg->feedback_ms || cfg->command_ms > 1000u ||
        cfg->feedback_ms > 1000u) return c->state;
    if (cfg->groups & YZ_WHEELS) {
        WheelSpeed_TypeDef test;
        const ChassisVelocity_TypeDef unit = {1, 1, 1};
        if (!MecanumWheel_Inverse(&cfg->geometry, &unit, &test) ||
            !positive(cfg->wheel_reduction) || !positive(cfg->max_rotor_rpm) ||
            cfg->max_rotor_rpm > 32767.0f || !positive(cfg->wheel_pi.Kp) ||
            !positive(cfg->wheel_reduction * YZ_RADPS_TO_RPM) ||
            cfg->wheel_pi.CurrentLimit < 1.0f ||
            cfg->wheel_pi.TargetDeadbandRPM >= cfg->max_rotor_rpm) return c->state;
        for (unsigned i = 0; i < WHEEL_COUNT; ++i)
            if (!Chassis_SpeedControl_Init(&c->pi[i], &cfg->wheel_pi)) return c->state;
    }
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        if ((cfg->groups & YZ_TRACKS) &&
            (!positive(cfg->max_track_radps) ||
             cfg->max_track_radps > cfg->track[i].range.VelocityMaxRadps)) return c->state;
        if ((cfg->groups & YZ_LEGS) && !valid_leg(&cfg->leg[i], cfg->leg_rate_radps))
            return c->state;
        if ((cfg->groups & YZ_LEGS) && cfg->dm.leg_mode == DM_MODE_MIT &&
            cfg->leg[i].max_rad - cfg->leg[i].min_rad <=
                4.0f * cfg->leg[i].dm.range.PositionMaxRad / 65535.0f) return c->state;
        if ((cfg->groups & YZ_TRACKS) && cfg->dm.track_mode == DM_MODE_MIT &&
            cfg->max_track_radps <= 2.0f * cfg->track[i].range.VelocityMaxRadps / 4095.0f)
            return c->state;
    }
    return c->state = YZ_NEED_STOP;
}

static YzState stop(YzChassis *c, YzState reason)
{
    c->barrier_ms = c->last_ms;
    c->out = (YzOutput){0};
    if (c->cfg.groups & YZ_WHEELS)
        for (unsigned i = 0; i < WHEEL_COUNT; ++i)
            Chassis_SpeedControl_Reset(&c->pi[i]);
    return c->state = reason;
}

static YzState check_feedback(const YzSample *s, unsigned n, uint32_t now, uint32_t timeout)
{
    for (unsigned i = 0; i < n; ++i) {
        if (!s[i].valid || now - s[i].stamp_ms > timeout) return YZ_FEEDBACK_LOST;
        if (s[i].fault || !isfinite(s[i].speed) || !isfinite(s[i].position_rad) ||
            !isfinite(s[i].torque_nm)) return YZ_MOTOR_FAULT;
    }
    return YZ_RUNNING;
}

bool yz_measure_wheels(const YzConfig *cfg, const YzFeedback *fb, ChassisVelocity_TypeDef *body)
{
    if (!cfg || !fb || !body || !positive(cfg->wheel_reduction)) return false;
    WheelSpeed_TypeDef measured;
    const float factor = cfg->wheel_reduction * YZ_RADPS_TO_RPM;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const int sign = cfg->wheel[i].sign;
        if ((sign != 1 && sign != -1) || !fb->wheel[i].valid || fb->wheel[i].fault) return false;
        measured.Radps[i] = fb->wheel[i].speed / (sign * factor);
    }
    return MecanumWheel_Forward(&cfg->geometry, &measured, body);
}

static bool drive(YzChassis *c, const YzCommand *cmd, const YzFeedback *fb,
                  float dt, YzOutput *out)
{
    const YzConfig *cfg = &c->cfg;
    WheelSpeed_TypeDef target;
    if (!MecanumWheel_Inverse(&cfg->geometry, &cmd->body, &target)) return false;
    const float factor = cfg->wheel_reduction * YZ_RADPS_TO_RPM;
    float peak = cfg->max_rotor_rpm;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const float k = cfg->wheel[i].sign * factor;
        out->rotor_rpm[i] = target.Radps[i] * k;
        if (!isfinite(out->rotor_rpm[i])) return false;
        peak = fmaxf(peak, fabsf(out->rotor_rpm[i]));
    }
    if (!yz_measure_wheels(cfg, fb, &out->measured)) return false;
    /* 四轮统一缩放，限速后仍保持请求的平移/旋转比例。 */
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        out->rotor_rpm[i] *= cfg->max_rotor_rpm / peak;
        const float raw = Chassis_SpeedControl_Update(&c->pi[i],
                             out->rotor_rpm[i], fb->wheel[i].speed, dt);
        if (!isfinite(raw) || fabsf(raw) > cfg->wheel_pi.CurrentLimit ||
            (fabsf(out->rotor_rpm[i]) > cfg->wheel_pi.TargetDeadbandRPM &&
             !c->pi[i].PID.HasHistory)) return false;
        out->current[i] = (int16_t)raw;
    }
    return true;
}

static bool tracks(const YzChassis *c, const YzCommand *cmd, uint32_t elapsed, YzOutput *out)
{
    const YzConfig *cfg = &c->cfg;
    float peak = cfg->max_track_radps;
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        float v = cfg->track[i].motor.sign * yz_track_motor_radps(cmd->pulley_radps[i]);
        if (!isfinite(v)) return false;
        out->track_radps[i] = v;
        peak = fmaxf(peak, fabsf(v));
    }
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        out->track_radps[i] *= cfg->max_track_radps / peak;
        if (cfg->dm.track_mode == DM_MODE_MIT && (c->out.active & YZ_TRACKS) &&
            c->out.track_radps[i] == 0 && out->track_radps[i] == 0) {
            const int32_t bias = c->out.neutral_ms[i];
            out->neutral_ms[i] = bias + (bias < 0 ? (int32_t)elapsed : -(int32_t)elapsed);
        }
    }
    return true;
}

static bool legs(const YzChassis *c, const YzCommand *cmd, const YzFeedback *fb,
                 float dt, YzOutput *out)
{
    const float step = c->cfg.leg_rate_radps * dt;
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        const YzLeg *l = &c->cfg.leg[i];
        const float measured = fb->leg[i].position_rad;
        const float sign = l->dm.motor.sign;
        const float q = (measured - l->zero_rad) * sign;
        const float goal = cmd->crank_rad[i];
        YzLegPose pose;
        if (!(q >= l->min_rad && q <= l->max_rad &&
              goal >= l->min_rad && goal <= l->max_rad) ||
            !yz_leg_pose(q, &pose) || !yz_leg_pose(goal, &pose)) return false;
        /* 第一次接管从实测位置起步。跟踪滞后时限制目标相对实测位置的超前量。 */
        const float prev = (c->out.active & YZ_LEGS) ? c->out.leg_rad[i] : measured;
        const float target = l->zero_rad + sign * goal;
        const float lead = c->cfg.leg_rate_radps * (float)c->cfg.feedback_ms * 0.001f;
        const float lo = fmaxf(prev - step, measured - lead);
        const float hi = fminf(prev + step, measured + lead);
        if (lo > hi) return false;
        out->leg_rad[i] = fminf(hi, fmaxf(lo, target));
        if (!yz_leg_pose((out->leg_rad[i] - l->zero_rad) * sign, &pose)) return false;
    }
    return true;
}

/* 相邻时间戳间隔小于半个 uint32_t 周期时，跨回绕仍可排序。 */
static bool newer(uint32_t a, uint32_t b)
{
    return a != b && (a - b) < UINT32_C(0x80000000);
}

YzState yz_step(YzChassis *c, uint32_t now, const YzCommand *cmd, const YzFeedback *fb)
{
    if (!c) return YZ_INVALID_CONFIG;
    if (c->state == YZ_INVALID_CONFIG || c->state == YZ_UNCONFIGURED) return c->state;

    const uint32_t elapsed = now - c->last_ms;
    const YzConfig *cfg = &c->cfg;
    c->last_ms = now;
    if (cmd && cmd->estop) return stop(c, YZ_ESTOP);
    if (!cmd || now - cmd->stamp_ms > cfg->command_ms) return stop(c, YZ_COMMAND_LOST);
    if (!cmd->groups) {
        if (c->state != YZ_IDLE && c->state != YZ_RUNNING && c->state != YZ_NEED_STOP &&
            !newer(cmd->stamp_ms, c->barrier_ms)) return c->state;
        return stop(c, YZ_IDLE);
    }
    /* 故障后即使通讯恢复也不能自动重启，需要收到新的停车指令。 */
    if (c->state != YZ_IDLE && c->state != YZ_RUNNING) return c->state;
    if ((c->state == YZ_IDLE && !newer(cmd->stamp_ms, c->barrier_ms)) ||
        (c->state == YZ_RUNNING && newer(c->last_command_ms, cmd->stamp_ms)))
        return stop(c, YZ_COMMAND_LOST);
    if ((cmd->groups & ~cfg->groups) ||
        (c->out.active && c->out.active != cmd->groups)) return stop(c, YZ_BAD_COMMAND);
    if (!elapsed || elapsed > cfg->max_step_ms) return stop(c, YZ_STEP_OVERRUN);
    if (!fb) return stop(c, YZ_FEEDBACK_LOST);

    const float dt = (float)elapsed * 0.001f;
    YzOutput out = {.active = cmd->groups};
    YzState status;
    if (cmd->groups & YZ_WHEELS) {
        status = check_feedback(fb->wheel, WHEEL_COUNT, now, cfg->feedback_ms);
        if (status != YZ_RUNNING) return stop(c, status);
        if (!drive(c, cmd, fb, dt, &out)) return stop(c, YZ_BAD_COMMAND);
    }
    if (cmd->groups & YZ_TRACKS) {
        status = check_feedback(fb->track, YZ_SIDES, now, cfg->feedback_ms);
        if (status != YZ_RUNNING) return stop(c, status);
        if (!tracks(c, cmd, elapsed, &out)) return stop(c, YZ_BAD_COMMAND);
    }
    if (cmd->groups & YZ_LEGS) {
        status = check_feedback(fb->leg, YZ_SIDES, now, cfg->feedback_ms);
        if (status != YZ_RUNNING) return stop(c, status);
        if (!legs(c, cmd, fb, dt, &out)) return stop(c, YZ_LEG_LIMIT);
    }
    c->last_command_ms = cmd->stamp_ms;
    c->out = out;
    return c->state = YZ_RUNNING;
}
