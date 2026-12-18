#include "yz_chassis.h"
#include "yz_can.h"
#include <math.h>
#include <stddef.h>

static bool positive(float v) { return isfinite(v) && v > 0.0f; }

static bool valid_loops(const YzConfig *cfg)
{
    const YzCascadeTune *t = &cfg->loops;
    if (!t->enabled) return true;
    if (cfg->groups & YZ_WHEELS) {
        const float vmax = cfg->max_rotor_rpm / (cfg->wheel_reduction * YZ_RADPS_TO_RPM);
        if (cfg->wheel_reduction < 1 || !positive(vmax)) return false;
        for (unsigned i = 0; i < WHEEL_COUNT; ++i)
            if (!yz_phase_valid(t->wheel[i], vmax)) return false;
    }
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        if (cfg->groups & YZ_TRACKS) {
            const float period = t->track_wrap_rad[i];
            if (cfg->dm.track_mode != DM_MODE_MIT ||
                !yz_phase_valid(t->track[i], cfg->max_track_radps) ||
                !(period > .02f * cfg->track[i].range.VelocityMaxRadps &&
                  period <= 2 * cfg->track[i].range.PositionMaxRad)) return false;
        }
        if (cfg->groups & YZ_LEGS) {
            if (cfg->dm.leg_mode != DM_MODE_MIT || !positive(t->leg_kp[i]) ||
                t->leg_kp[i] > cfg->dm.leg_kp / cfg->dm.leg_kd ||
                t->leg_kp[i] * (YZ_PHASE_MAX_AGE_MS * .001f) >= 1 ||
                cfg->leg_rate_radps < 4 * cfg->leg[i].dm.range.VelocityMaxRadps / 4095.0f)
                return false;
        }
    }
    return true;
}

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
    if (!valid_loops(cfg)) return c->state;
    c->drive_limit_rpm = cfg->sc_speed ? YZ_RPM_MAX : cfg->max_rotor_rpm;
    return c->state = YZ_NEED_STOP;
}

static YzState stop(YzChassis *c, YzState reason)
{
    c->barrier_ms = c->last_ms;
    c->out = (YzOutput){0};
    if (c->cfg.sc_speed) c->drive_limit_rpm = YZ_RPM_MAX;
    if (reason == YZ_IDLE) c->angle_fault_id = c->stalled_id = 0;
    for (unsigned i = 0; i < YZ_SIDES; ++i)
        c->leg_axis[i] = c->track_axis[i] = (YzAxis){0};
    if (c->cfg.groups & YZ_WHEELS)
        for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
            c->wheel_axis[i] = (YzAxis){0};
            Chassis_SpeedControl_Reset(&c->pi[i]);
        }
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

static bool wheel_loop(YzChassis *c, const YzFeedback *fb, unsigned i, float peak, float *rpm)
{
    const YzConfig *cfg = &c->cfg;
    const YzEncoder *e = &fb->encoder[i];
    const YzSample *s = &fb->wheel[i];
    YzAxis *a = &c->wheel_axis[i];
    a->drive_wheel = cfg->wheel_current_only;
    const float ceiling = cfg->sc_speed ? c->drive_limit_rpm : cfg->max_rotor_rpm;
    /* 混合运动中仅有很小残量的轮子可释放。所有轮一起慢走时保留微动。 */
    a->weak = a->drive_wheel && fabsf(*rpm) < fminf(90, .22f * peak);
    const float effort = .60f * cfg->wheel_pi.CurrentLimit;
    a->loaded = fabsf((float)c->out.current[i]) >= effort ||
                fabsf((float)fb->wheel_current[i]) >= effort;
    const float factor = cfg->wheel_reduction * YZ_RADPS_TO_RPM;
    const float nominal = fabsf(*rpm) <= cfg->wheel_pi.TargetDeadbandRPM ? 0 : *rpm / factor;
    const bool update = !a->active || a->stamp != s->stamp_ms;
    float delta = 0;
    if (!e->valid || c->last_ms - s->stamp_ms > YZ_PHASE_MAX_AGE_MS ||
        (a->active && (a->epoch != e->epoch ||
         !yz_count_delta(e->counts, a->counts, cfg->wheel_reduction, &delta))) ||
        !yz_follow_rotation(a, cfg->loops.wheel[i], ceiling / factor,
                            nominal, s->speed / factor, delta, s->stamp_ms)) {
        c->angle_fault_id = cfg->wheel[i].id;
        if (a->stalled) c->stalled_id = c->angle_fault_id;
        return false;
    }
    if (update) a->counts = e->counts;
    a->epoch = e->epoch;
    *rpm = fminf(ceiling, fmaxf(-ceiling, factor * a->request));
    return true;
}

static bool drive(YzChassis *c, const YzCommand *cmd, const YzFeedback *fb,
                  float dt, YzOutput *out)
{
    const YzConfig *cfg = &c->cfg;
    WheelSpeed_TypeDef target;
    if (!MecanumWheel_Inverse(&cfg->geometry, &cmd->body, &target)) return false;
    const float factor = cfg->wheel_reduction * YZ_RADPS_TO_RPM;
    const float ceiling = cfg->sc_speed ? c->drive_limit_rpm : cfg->max_rotor_rpm;
    float peak = 0;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const float k = cfg->wheel[i].sign * factor;
        out->rotor_rpm[i] = target.Radps[i] * k;
        if (!isfinite(out->rotor_rpm[i])) return false;
        peak = fmaxf(peak, fabsf(out->rotor_rpm[i]));
    }
    if (!yz_measure_wheels(cfg, fb, &out->measured)) return false;
    /* 四轮统一缩放，限速后仍保持请求的平移/旋转比例。 */
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        out->rotor_rpm[i] *= ceiling / fmaxf(ceiling, peak);
        if (cfg->loops.enabled && !wheel_loop(c, fb, i, fminf(ceiling, peak),
                                             &out->rotor_rpm[i])) return false;
        const float raw = Chassis_SpeedControl_Update(&c->pi[i],
                             out->rotor_rpm[i], fb->wheel[i].speed, dt);
        if (!isfinite(raw) || fabsf(raw) > cfg->wheel_pi.CurrentLimit ||
            (fabsf(out->rotor_rpm[i]) > cfg->wheel_pi.TargetDeadbandRPM &&
             !c->pi[i].PID.HasHistory)) return false;
        out->current[i] = (int16_t)raw;
    }
    return true;
}

static bool tracks(YzChassis *c, const YzCommand *cmd, const YzFeedback *fb,
                   uint32_t elapsed, YzOutput *out)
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
        if (cfg->loops.enabled) {
            const YzSample *s = &fb->track[i];
            const YzDm *d = &cfg->track[i];
            YzAxis *a = &c->track_axis[i];
            const bool update = !a->active || s->stamp_ms != a->stamp;
            float delta = 0;
            if (c->last_ms - s->stamp_ms > YZ_PHASE_MAX_AGE_MS ||
                (a->active && !yz_track_delta(s->position_rad, a->last_angle,
                    cfg->loops.track_wrap_rad[i], d->range.VelocityMaxRadps,
                    s->stamp_ms - a->stamp, &delta)) ||
                !yz_follow_rotation(a, cfg->loops.track[i], cfg->max_track_radps,
                    out->track_radps[i], s->speed, delta, s->stamp_ms)) {
                c->angle_fault_id = d->motor.id;
                return false;
            }
            if (update) a->last_angle = s->position_rad;
            out->track_radps[i] = a->request;
            if (cfg->field.mode==YZ_STEP_200 && a->request==0) {
                /* 正常暂停、越沿减速在最终 MIT 力矩范围内制动。故障和
                 * 关停走独立 FD 路径，不经此处，不因减速延后失能。 */
                const float bin=2*d->range.VelocityMaxRadps/4095.f;
                const float room=(cfg->field.torque_trip_nm[i]-d->range.TorqueMaxNm/4095.f)
                                 /cfg->dm.track_kd-2*bin;
                if (!(room>0)) return false;
                const float v=fmaxf(0,fabsf(s->speed)-room);
                if (v>cfg->max_track_radps) return false;
                out->track_radps[i]=copysignf(v,s->speed);
            }
        }
        if (cfg->dm.track_mode == DM_MODE_MIT && (c->out.active & YZ_TRACKS) &&
            c->out.track_radps[i] == 0 && out->track_radps[i] == 0) {
            const int32_t bias = c->out.neutral_ms[i];
            out->neutral_ms[i] = bias + (bias < 0 ? (int32_t)elapsed : -(int32_t)elapsed);
        }
    }
    return true;
}

/* MIT 原生力矩为 Kp*(p_wire-p)+Kd*(v_wire-v)。将外环速度请求分到
 * 速度字段和位置弹簧，二者合成 Kd*(v_request-v)，不重复叠加位置误差。
 * 斜坡停下时速度字段立即回零，位置弹簧仍在目标和实测之间。 */
static bool leg_loop(YzChassis *c, const YzCommand *cmd, const YzSample *s, unsigned i, float dt,
                     float prev, YzOutput *out)
{
    const YzConfig *cfg = &c->cfg;
    const YzLeg *l = &cfg->leg[i];
    const float measured = s->position_rad;
    const float ref = out->leg_rad[i];
    const float err = ref - measured;
    const float limit = cfg->leg_rate_radps;
    const float rate = (ref - prev) / dt;
    const float bin = 2 * l->dm.range.PositionMaxRad / 65535.0f;
    const float q = (measured - l->zero_rad) * l->dm.motor.sign;
    YzAxis *a = &c->leg_axis[i];
    if (c->last_ms - s->stamp_ms > YZ_PHASE_MAX_AGE_MS ||
        (a->active && (s->stamp_ms - a->stamp > YZ_PHASE_MAX_AGE_MS ||
         fabsf(measured - a->last_angle) > 2 * bin +
             (s->stamp_ms - a->stamp + 1) * .001f * l->dm.range.VelocityMaxRadps))) {
        c->angle_fault_id = l->dm.motor.id;
        return false;
    }
    /* 用本拍斜坡速率前馈，角度外环只纠正上拍末的位置偏差。
     * 未到目标时不越过目标，停坡或斜坡与误差异号时仅靠角度反馈。 */
    const float kp = cfg->loops.leg_kp[i];
    const float raw = rate * err > 0 ? rate + kp * (prev - measured) : kp * err;
    const float cap = fminf(limit, fabsf(err) / dt);
    const float request = err * raw > 0 ? copysignf(fminf(cap, fabsf(raw)), err) : 0;
    /* 同时限制合成平衡点 p + v*Kd/Kp。即使经过反馈量化，速度前馈
     * 也不能把平衡点推到机械限位之外。 */
    const float remaining = request * l->dm.motor.sign > 0 ? l->max_rad - q : q - l->min_rad;
    const float speed_bin = 2 * l->dm.range.VelocityMaxRadps / 4095.0f;
    float safe_rate = fmaxf(0, (remaining - 2 * bin) * (cfg->dm.leg_kp / cfg->dm.leg_kd)
                             - speed_bin);
    const YzFieldLimits *f=&cfg->field;
    if (f->mode) {
        const float kp_wire=floorf(cfg->dm.leg_kp*4095.f/500.f)*500.f/4095.f;
        const float tq_bin=2*l->dm.range.TorqueMaxNm/4095.f;
        const float kd=cfg->dm.leg_kd;
        const float down=-l->dm.motor.sign;
        const float approach=q-l->min_rad-f->clearance_rad-2*bin;
        const float reserve=kd*speed_bin+tq_bin;
        const float max_bias=fminf(f->assist_limit_nm[i],approach*kp_wire-reserve);
        float bias=0;
        if (!yz_pair_unloaded(f->mode) && f->assist_limit_nm[i]>0) {
            const float old=down*c->out.leg_assist_nm[i];
            const float slew=f->assist_rate_nmps[i]*dt;
            /* 只积累实测阻力下、上一拍未跟上的下伸误差。暂停冻结，
             * 反向误差、回落到卸载区或离开受载段时逐拍撤除。 */
            const float lag=down*(prev-measured);
            const float effort=down*s->torque_nm;
            if (!cmd->support_load || cmd->release_support[i]) bias=fmaxf(0,old-slew);
            else if (cmd->freeze_support) bias=old;
            else if (lag < -bin || effort < -f->unload_max_nm[i]) bias=fmaxf(0,old-slew);
            else if (lag>bin && effort>f->unload_max_nm[i])
                bias=fminf(f->assist_limit_nm[i],old+slew*fminf(1,lag/f->hold_drift_rad));
            else bias=old;
            if (!(bias>=0 && bias<=max_bias)) return false;
            out->leg_assist_nm[i]=down*bias;
        }
        const float budget=(remaining-f->clearance_rad-2*bin)*kp_wire
                            -reserve-(request*down>0 ? bias : 0);
        safe_rate=fminf(safe_rate,fmaxf(0,budget/kd));
    }
    const float v = copysignf(fminf(safe_rate, fabsf(request)), request);
    const float wire = rate * v > 0 ? copysignf(fminf(fabsf(rate), fabsf(v)), v) : 0;
    out->leg_wire_radps[i] = wire;
    out->leg_wire_rad[i] = measured + (v - wire) * (cfg->dm.leg_kd / cfg->dm.leg_kp);
    *a = (YzAxis){.active = true, .stamp = s->stamp_ms, .last_angle = measured,
                  .angle_error = err, .nominal = rate, .request = v, .measured = s->speed};
    return true;
}

static bool legs(YzChassis *c, const YzCommand *cmd, const YzFeedback *fb,
                 float dt, YzOutput *out)
{
    /* 轨迹斜坡不能用尽速度上限。另一侧负荷和 MIT 量化会造成跟踪偏差，
     * 串级控制预留 15% 追赶速度，限速、跟随与机械限位本身不放宽。 */
    const float step = c->cfg.leg_rate_radps * dt * (c->cfg.loops.enabled ? .85f : 1.0f);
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
        const bool capture = c->cfg.loops.enabled && cmd->capture_legs;
        const float prev = !capture && (c->out.active & YZ_LEGS) ? c->out.leg_rad[i] : measured;
        const float target = capture ? measured : l->zero_rad + sign * goal;
        const float lead = c->cfg.leg_rate_radps * (float)c->cfg.feedback_ms * 0.001f;
        const float lo = fmaxf(prev - step, measured - lead);
        const float hi = fminf(prev + step, measured + lead);
        if (lo > hi) return false;
        out->leg_rad[i] = fminf(hi, fmaxf(lo, target));
        if (!yz_leg_pose((out->leg_rad[i] - l->zero_rad) * sign, &pose)) return false;
        if (c->cfg.loops.enabled && !leg_loop(c,cmd,&fb->leg[i],i,dt,prev,out)) return false;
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
        if (!drive(c, cmd, fb, dt, &out))
            return stop(c, c->angle_fault_id ? YZ_ANGLE_FAULT : YZ_BAD_COMMAND);
    }
    if (cmd->groups & YZ_TRACKS) {
        status = check_feedback(fb->track, YZ_SIDES, now, cfg->feedback_ms);
        if (status != YZ_RUNNING) return stop(c, status);
        if (!tracks(c, cmd, fb, elapsed, &out))
            return stop(c, c->angle_fault_id ? YZ_ANGLE_FAULT : YZ_BAD_COMMAND);
    }
    if (cmd->groups & YZ_LEGS) {
        status = check_feedback(fb->leg, YZ_SIDES, now, cfg->feedback_ms);
        if (status != YZ_RUNNING) return stop(c, status);
        if (!legs(c, cmd, fb, dt, &out))
            return stop(c, c->angle_fault_id ? YZ_ANGLE_FAULT : YZ_LEG_LIMIT);
    }
    c->last_command_ms = cmd->stamp_ms;
    c->out = out;
    return c->state = YZ_RUNNING;
}
