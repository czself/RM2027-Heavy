/* 本车的上电核对、双腿专用试验和受控退出。无寄存器写入。 */
#include "yz_field.h"
#include <math.h>
#include <string.h>

static bool positive(float x) { return isfinite(x) && x > 0; }
static bool newer(uint32_t a, uint32_t b) { return a != b && a - b < 0x80000000u; }

static bool clear(const YzConfig *c, unsigned side, float q)
{
    const YzLeg *l = &c->leg[side];
    return q > l->min_rad + c->field.clearance_rad &&
           q < l->max_rad - c->field.clearance_rad;
}

bool yz_field_valid(const YzMotion *m)
{
    const YzConfig *c = &m->core.cfg;
    const YzFieldLimits *f = &c->field;
    const YzTuning *t = &m->tune;
    const bool pair = yz_pair(f->mode);
    if ((!pair && f->mode != YZ_STEP_200) ||
        c->groups != (pair ? YZ_WHEELS | YZ_LEGS : YZ_ALL) ||
        !c->loops.enabled || c->sc_speed || c->wheel_current_only ||
        !c->dm.serial_master_zero || c->dm.track_mode != DM_MODE_MIT ||
        c->dm.leg_mode != DM_MODE_MIT || !f->single_axes_checked ||
        !f->independent_cutoff || !f->catch_checked ||
        (!yz_pair_unloaded(f->mode) && !f->sync_checked) ||
        (!pair && (!f->load_checked || !f->support_checked))) return false;

    if (!positive(t->skew_rad) || !positive(t->leg_lag_rad) ||
        t->leg_lag_rad >= fminf(.5f*t->skew_rad, c->leg_rate_radps*c->feedback_ms*.001f) ||
        !positive(f->clearance_rad) || f->clearance_rad <= t->leg_lag_rad ||
        !positive(f->hold_drift_rad) || f->hold_drift_rad >= f->clearance_rad ||
        !f->max_watchdog_ms || f->max_watchdog_ms >= YZ_RADIO_TIMEOUT_MS ||
        f->hold_ms < 100 || f->hold_ms >= f->phase_ms ||
        f->phase_ms >= f->total_ms || f->total_ms > 120000 ||
        t->lag_ms <= c->feedback_ms || t->lag_ms >= f->phase_ms ||
        f->rotor_trip_rpm <= c->max_rotor_rpm || f->current_trip <= c->wheel_pi.CurrentLimit ||
        !f->wheel_temp) return false;
    if (pair) {
        if (!positive(f->pair_travel_rad) || f->pair_travel_rad <= 2*f->hold_drift_rad ||
            f->pair_travel_rad >= .85f*c->leg_rate_radps*f->phase_ms*.001f) return false;
    } else if (!positive(f->max_lateral_m) || !positive(f->max_yaw_rad)) return false;

    if (f->mode==YZ_PAIR_UP_FIRST) {
        /* 到达回程终点和失能后各可产生一次允许范围内的偏移。 */
        if (!positive(f->return_margin_rad) || f->return_margin_rad<=f->clearance_rad ||
            f->return_margin_rad<=2*f->hold_drift_rad ||
            f->pair_travel_rad-f->return_margin_rad<=2*f->hold_drift_rad) return false;
    } else if (f->return_margin_rad!=0) return false;

    for (unsigned i=0; i<4; ++i) {
        const YzDm *d = i<2 ? &c->track[i] : &c->leg[i-2].dm;
        if (c->wheel[i].bus != 1 || c->wheel[i].id != i+1 ||
            d->motor.bus != 1 || d->motor.id != i+5 || d->master_id != 0 ||
            d->range.PositionMaxRad != 12.5f ||
            d->range.VelocityMaxRadps != (i<2 ? 30.f : 10.f) ||
            d->range.TorqueMaxNm != (i<2 ? 10.f : 28.f) ||
            !f->dm_temp[i] || !positive(f->torque_trip_nm[i]) ||
            f->torque_trip_nm[i] >= d->range.TorqueMaxNm ||
            !(f->speed_trip_radps[i] > (i<2 ? c->max_track_radps : c->leg_rate_radps) &&
              f->speed_trip_radps[i] < d->range.VelocityMaxRadps)) return false;
        /* 双腿试验不使能 5、6，只检查它们保持失能。 */
        if ((!pair || i>=2) && (!f->watchdog[i] || f->watchdog_min_ms[i] <= 3*YZ_TICK_MS ||
            f->watchdog_test_ms[i] < f->watchdog_min_ms[i] ||
            f->watchdog_test_ms[i] > f->max_watchdog_ms)) return false;
    }
    for (unsigned i=0; i<2; ++i) {
        if (c->leg[i].dm.motor.sign != (i ? 1 : -1) ||
            !(f->unload_max_nm[i] > 0 && f->unload_max_nm[i] < f->torque_trip_nm[i+2]) ||
            f->hold_drift_rad <= 2*25.f/65535.f ||
            t->leg_lag_rad <= 2*25.f/65535.f) return false;
        if (!yz_pair_unloaded(f->mode) &&
            !(f->load_min_nm[i] > f->unload_max_nm[i] &&
              f->load_min_nm[i] < f->torque_trip_nm[i+2])) return false;
        if (!yz_pair_unloaded(f->mode)) {
            const float travel=pair ? f->pair_travel_rad : m->support[YZ_UP]-m->raised[YZ_UP];
            if (!(f->release_span_rad[i]>f->hold_drift_rad &&
                  f->release_span_rad[i]<.5f*travel)) return false;
            const float cap=f->assist_limit_nm[i], rate=f->assist_rate_nmps[i];
            const float kp=floorf(c->dm.leg_kp*4095.f/500.f)*500.f/4095.f;
            const float kd=floorf(c->dm.leg_kd*4095.f/5.f)*5.f/4095.f;
            const float error=fminf(.005f,fminf(t->leg_lag_rad,f->hold_drift_rad));
            const float reserve=kp*25.f/65535.f+kd*20.f/4095.f+56.f/4095.f;
            /* 没有补偿时，只能依靠允许角误差内的静态力矩。无法提供
             * 所需支承力、或卸载前无法撤完补偿的配置，禁止出力。 */
            if (!(cap>=0 && cap+reserve<f->torque_trip_nm[i+2]) ||
                (cap==0 ? rate!=0 :
                    (!positive(rate) || cap<=56.f/4095.f ||
                     cap/rate>=f->phase_ms*.001f || rate*YZ_TICK_MS*.001f>cap)) ||
                cap+kd*fminf(c->leg_rate_radps,c->loops.leg_kp[i]*error)
                    <= f->load_min_nm[i]+reserve ||
                (!pair && (m->raised[YZ_UP]-c->leg[i].min_rad-f->clearance_rad)*kp<=cap+reserve))
                return false;
        } else if (f->assist_limit_nm[i] || f->assist_rate_nmps[i]) return false;
        if (!pair && (c->dm.track_kd*60.f/4095.f*2+10.f/4095.f >= f->torque_trip_nm[i] ||
            c->dm.track_kd*t->track_lag_radps<=t->contact_nm + 10.f/4095.f)) return false;
        if (!pair && (t->contact_nm >= f->torque_trip_nm[i] ||
            !clear(c,i,t->home_rad) || !clear(c,i,m->raised[YZ_UP]) ||
            !clear(c,i,m->support[YZ_UP]) ||
            !(m->raised[YZ_UP] < m->support[YZ_UP] && m->support[YZ_UP] < t->home_rad)))
            return false;
    }
    return true;
}

uint8_t yz_field_rid(unsigned index)
{
    static const uint8_t rid[YZ_REG_ROUNDS] = {8,7,10,14,21,22,23,9};
    return index < YZ_REG_ROUNDS ? rid[index] : 0;
}

bool yz_field_register(const YzConfig *c, uint8_t id, uint8_t rid, uint32_t value)
{
    if (!c || id < 5 || id > 8) return false;
    const YzDm *d = id < 7 ? &c->track[id-5] : &c->leg[id-7].dm;
    float v;
    memcpy(&v, &value, sizeof v);
    switch (rid) {
    case 8: return value == id;
    case 7: return value == 0;
    case 10: return value == DM_MODE_MIT;
    case 14: return value == 0x30323037u;
    case 21: return v == d->range.PositionMaxRad;
    case 22: return v == d->range.VelocityMaxRadps;
    case 23: return v == d->range.TorqueMaxNm;
    case 9: return value == c->field.watchdog[id-5];
    default: return false;
    }
}

/* 每拍一个批次。0xFC 只有一拍，之后必须通过单独的 0xCC 状态查询。 */
YzBatch yz_field_batch(const YzMotion *m)
{
    if (!m->core.cfg.field.mode || m->reason == YZ_CONFIG) return YZ_BATCH_NONE;
    if (m->field.closing)
        return m->field.disabled ? YZ_BATCH_STOP_POLL : YZ_BATCH_DISABLE;
    if (m->stage == YZ_PREFLIGHT)
        return m->field.check_step < YZ_REG_ROUNDS ? YZ_BATCH_REG : YZ_BATCH_OFF_POLL;
    if (m->stage == YZ_STARTING) return YZ_BATCH_ENABLE;
    if (m->stage == YZ_REFRESH) return YZ_BATCH_ON_POLL;
    return m->field.engaged && m->core.state == YZ_RUNNING ? YZ_BATCH_CONTROL : YZ_BATCH_NONE;
}

bool yz_field_settled(const YzFeedback *fb)
{
    return fabsf(fb->leg[0].speed) < .03f && fabsf(fb->leg[1].speed) < .03f;
}

bool yz_field_unloaded(const YzMotion *m, const YzFeedback *fb)
{
    for (unsigned i=0; i<2; ++i)
        if (m->core.out.leg_assist_nm[i] ||
            !(fabsf(fb->leg[i].torque_nm) <= m->core.cfg.field.unload_max_nm[i])) return false;
    return true;
}

bool yz_field_load(const YzMotion *m, const YzFeedback *fb)
{
    for (unsigned i=0; i<2; ++i) {
        /* 下伸方向为曲柄负向。反向制动或单腿顶住不能充当双侧承重。 */
        const float down = -m->core.cfg.leg[i].dm.motor.sign * fb->leg[i].torque_nm;
        if (!(down >= m->core.cfg.field.load_min_nm[i])) return false;
    }
    return true;
}

static bool wheels(const YzMotion *m, const YzFeedback *fb, bool quiet)
{
    if (fb->wheel_trip) return false;
    for (unsigned i=0; i<4; ++i) {
        const YzSample *s = &fb->wheel[i];
        if (!s->valid || !fb->encoder[i].valid || s->fault || !isfinite(s->speed) ||
            m->last_ms - s->stamp_ms > YZ_TICK_MS || (quiet && fabsf(s->speed)>36))
            return false;
    }
    return true;
}

/* 日志沿用 axis 字段。双轴偏差和整组故障不归因于单台电机。 */
static YzReason axis_fault(YzMotion *m, unsigned i, YzReason reason)
{
    const YzConfig *c=&m->core.cfg;
    m->lagged_dm=i<2 ? c->track[i].motor.id : c->leg[i-2].dm.motor.id;
    return reason;
}

static YzReason sample(YzMotion *m, const YzFeedback *fb, bool enabled, bool quiet)
{
    const YzConfig *c = &m->core.cfg;
    const bool pair = yz_pair(c->field.mode);
    float q[2];
    if (fb->dm_trip || fb->wheel_trip) return YZ_PROTECTION;
    if (!wheels(m,fb,quiet || pair)) return YZ_WHEELS_MISSING;
    for (unsigned i=0; i<4; ++i) {
        const YzSample *s = i<2 ? &fb->track[i] : &fb->leg[i-2];
        const bool active = enabled && (!pair || i>=2);
        if (!s->valid || m->last_ms - s->stamp_ms > YZ_TICK_MS ||
            s->dm_status != (unsigned)active || (active && s->fault))
            return axis_fault(m,i,YZ_DM_FAULT);
        if (!s->mos_temp || !s->rotor_temp || s->mos_temp >= c->field.dm_temp[i] ||
            s->rotor_temp >= c->field.dm_temp[i] || !isfinite(s->position_rad) ||
            !(fabsf(s->speed)<c->field.speed_trip_radps[i]) ||
            !(fabsf(s->torque_nm)<c->field.torque_trip_nm[i])) return axis_fault(m,i,YZ_PROTECTION);
        if ((quiet || (!active && pair)) && fabsf(s->speed) >= .05f)
            return axis_fault(m,i,YZ_POSE);
        if (i<2) continue;
        const YzLeg *l = &c->leg[i-2];
        q[i-2] = l->dm.motor.sign*(s->position_rad-l->zero_rad);
        if (!clear(c,i-2,q[i-2])) return axis_fault(m,i,YZ_POSE);
    }
    return fabsf(q[0]-q[1]) > m->tune.skew_rad ? YZ_SKEW : YZ_OK;
}

static YzReason start_pose(YzMotion *m, const YzFeedback *fb, bool first)
{
    const YzConfig *c = &m->core.cfg;
    if (!yz_field_unloaded(m,fb)) return YZ_POSE;
    /* 从首个独立失能复读到使能后的首次刷新，不把单次的低速当作静止。 */
    for (unsigned i=0; i<4; ++i) {
        const YzSample *d=i<2 ? &fb->track[i] : &fb->leg[i-2];
        if (!yz_dm_quiet_position(&m->field.still[i],d->position_rad,first))
            return axis_fault(m,i,YZ_POSE);
    }
    for (unsigned i=0; i<2; ++i) {
        const YzLeg *l = &c->leg[i];
        float q = l->dm.motor.sign*(fb->leg[i].position_rad-l->zero_rad);
        if (first) {
            m->field.origin[i] = q;
            m->field.turnaround[i] = q + yz_pair_direction(c->field.mode,false)*c->field.pair_travel_rad;
        }
        if (fabsf(q-m->field.origin[i]) >= .005f) return axis_fault(m,i+2,YZ_POSE);
        if (yz_pair(c->field.mode)) {
            if (!clear(c,i,m->field.turnaround[i]) ||
                !clear(c,i,m->field.origin[i]+c->field.return_margin_rad))
                return axis_fault(m,i+2,YZ_POSE);
        } else if (fabsf(q-m->tune.home_rad) >= YZ_FIELD_HOME_TOL_RAD)
            return axis_fault(m,i+2,YZ_POSE);
    }
    return YZ_OK;
}

/* 双腿试验中轮和履带均不得行走。沿用停机检查的单轮和单履带位移门槛，
 * 同时保留停机前的独立锚点，避免先向一侧滑动、关停后反向滑过原点。 */
static const float wheel_travel_m=.01f, track_travel_rad=.005f;

static YzReason pair_drift(YzMotion *m, const YzFeedback *fb, bool tracks)
{
    const YzConfig *c=&m->core.cfg;
    for (unsigned i=0;i<4;i++) {
        const YzEncoder *a=&m->field.pair_wheels[i], *b=&fb->encoder[i];
        float delta;
        if (!a->valid || !b->valid || a->epoch!=b->epoch ||
            !yz_count_delta(b->counts,a->counts,c->wheel_reduction,&delta))
            return YZ_WHEELS_MISSING;
        if (!(fabsf(delta)*c->geometry.WheelRadiusM < wheel_travel_m)) return YZ_TRAVEL;
    }
    if (tracks) {
        for (unsigned i=0;i<2;i++) {
            if (!(fabsf(fb->track[i].position_rad-m->field.pair_tracks[i]) < track_travel_rad))
                return axis_fault(m,i,YZ_TRAVEL);
        }
    }
    return YZ_OK;
}

/* 完成动作后从最后一个带电反馈检查回落和轮移，不允许中途重设原点。 */
static bool stayed(const YzMotion *m, const YzFeedback *fb, bool fd)
{
    const YzConfig *c=&m->core.cfg;
    if (fb->dm_trip || fb->wheel_trip || !yz_field_unloaded(m,fb)) return false;
    for (unsigned i=0;i<4;++i) {
        const YzSample *d=i<2 ? &fb->track[i] : &fb->leg[i-2];
        const YzEncoder *a=&m->field.before_off_wheels[i], *b=&fb->encoder[i];
        float delta;
        if (!(a->valid && b->valid && a->epoch==b->epoch) ||
            !yz_count_delta(b->counts,a->counts,c->wheel_reduction,&delta) ||
            fabsf(delta)*c->geometry.WheelRadiusM >= wheel_travel_m ||
            !fb->wheel[i].valid || fb->wheel[i].fault || m->last_ms-fb->wheel[i].stamp_ms>YZ_TICK_MS)
            return false;
        if (fd && i<2 && yz_pair(c->field.mode)) continue;
        if (i>=2 && c->field.mode==YZ_PAIR_UP_FIRST) {
            const YzLeg *leg=&c->leg[i-2];
            const float q=(d->position_rad-leg->zero_rad)*leg->dm.motor.sign;
            if (!(q>m->field.origin[i-2]) || !clear(c,i-2,q)) return false;
        }
        if (!d->valid || d->dm_status || m->last_ms-d->stamp_ms>YZ_TICK_MS ||
            !(fabsf(d->position_rad-m->field.before_off[i]) <
              (i<2 ? track_travel_rad : c->field.hold_drift_rad))) return false;
    }
    return true;
}

/* 只在明确收到整批失能应答后转为查询。运动中断电或总线损坏可能
 * 永远没有确认，此时不再开放运动，也不依赖遥控链路来继续停机。 */
static void closing(YzMotion *m, const YzFeedback *fb, uint32_t prev)
{
    YzFieldState *s = &m->field;
    const bool pair = yz_pair(m->core.cfg.field.mode);
    const YzBatch batch = yz_field_batch(m);
    const uint8_t expected = batch==YZ_BATCH_DISABLE && pair ? YZ_BOTH_LEGS : YZ_ALL_DM;
    const bool complete = fb && fb->receipt.kind == batch && fb->receipt.stamp_ms == prev &&
                          fb->receipt.mask == expected &&
                          (batch!=YZ_BATCH_DISABLE || fb->fd_replies==expected);
    s->ack_mask = fb && fb->receipt.stamp_ms == prev ? fb->receipt.mask : 0;
    if (batch==YZ_BATCH_DISABLE) s->missed_fd|=expected & ~(fb ? fb->fd_replies : 0);
    ++s->stop_round;
    /* 即使已经进入故障态，缺拍也不能拼接前后的静止计数。 */
    if (!complete || prev+YZ_TICK_MS!=m->last_ms) {
        s->disabled = false;
        s->quiet_rounds = 0;
        if (m->stage != YZ_FAULT) yz_motion_abort(m, m->last_ms, YZ_UNCONFIRMED);
        return;
    }
    if (m->stage!=YZ_FAULT && m->last_ms-s->phase_begin_ms >= m->core.cfg.field.phase_ms)
        yz_motion_abort(m,m->last_ms,YZ_UNCONFIRMED);
    if (s->complete && (!stayed(m,fb,!s->disabled) ||
                        (pair && pair_drift(m,fb,s->disabled)!=YZ_OK))) {
        s->complete=false;
        yz_motion_abort(m,m->last_ms,fb->dm_trip || fb->wheel_trip ? YZ_PROTECTION : YZ_LOAD);
    }
    if (!s->disabled) {
        s->disabled = true;
        return;
    }
    /* 早前故障锁存保留给诊断。失能后的新应答另行判断静止。 */
    bool still = true;
    for (unsigned i=0; i<4; ++i) {
        const YzSample *d = i<2 ? &fb->track[i] : &fb->leg[i-2];
        if (!d->valid || d->dm_status || m->last_ms-d->stamp_ms > YZ_TICK_MS) {
            s->disabled = false;
            s->quiet_rounds = 0;
            return;
        }
        if (!(fabsf(d->speed) < .05f) ||
            !yz_dm_quiet_position(&s->still[i],d->position_rad,!s->quiet_rounds) ||
            !fb->wheel[i].valid || fb->wheel[i].fault || m->last_ms-fb->wheel[i].stamp_ms > YZ_TICK_MS ||
            !(fabsf(fb->wheel[i].speed) <= 36)) still = false;
    }
    s->quiet_rounds = still ? s->quiet_rounds+1 : 0;
    if (s->quiet_rounds == YZ_STILL_ROUNDS) {
        s->engaged = s->closing = false;
        s->stopped = true;
        m->guard_ms = m->last_ms;
        if (m->stage != YZ_FAULT)
            yz_motion_enter(m, s->complete ? YZ_DONE : YZ_LOCKED);
    }
}

void yz_field_stop(YzMotion *m, bool complete)
{
    yz_step(&m->core,m->last_ms,&(YzCommand){.stamp_ms=m->last_ms,.estop=true},NULL);
    m->field.complete = complete;
    m->field.closing = true;
    m->body = (ChassisVelocity_TypeDef){0};
    m->pulley_radps = 0;
    m->power = (YzPowerReport){0};
    yz_motion_enter(m,YZ_DISABLING);
}

/* true 表示本拍已处理，调用者不得再计算运动输出。 */
bool yz_field_guard(YzMotion *m, const YzRadio *r, YzFeedback *fb, uint32_t delta)
{
    const uint32_t now = m->last_ms;
    YzFieldState *s = &m->field;
    const YzFieldLimits *f = &m->core.cfg.field;
    const bool pair = yz_pair(f->mode);
    YzReason why = YZ_INTERLOCK;
    if (s->closing) {
        closing(m,fb,now-delta);
        return true;
    }
    if (!r || !r->valid || now-r->stamp_ms >= YZ_RADIO_TIMEOUT_MS) {
        why = YZ_LINK;
        goto fault;
    }
    if (!r->enabled) {
        if (s->engaged) { yz_field_stop(m,false); return true; }
        if ((m->stage == YZ_FAULT || s->stopped) && !newer(r->stamp_ms,m->guard_ms))
            return true;
        m->breaks = r->breaks;
        m->guard_ms = r->stamp_ms;
        m->reason = YZ_OK;
        if (fb) {
            fb->wheel_trip = fb->dm_trip = 0;
            fb->receipt = (YzReceipt){0};
        }
        yz_step(&m->core,now,&(YzCommand){.stamp_ms=now},NULL);
        yz_motion_enter(m,yz_radio_neutral(r) ? YZ_READY : YZ_LOCKED);
        return true;
    }
    if (m->stage == YZ_FAULT || m->stage == YZ_DONE) return true;
    if (!fb || !delta || delta > YZ_TICK_MS || m->breaks != r->breaks ||
        r->mode != (pair ? YZ_MIDDLE : YZ_UP) || r->height != (pair ? YZ_DOWN : YZ_UP) ||
        r->forward || r->left || r->yaw || r->extend) goto fault;
    const bool starting = m->stage==YZ_READY || m->stage==YZ_PREFLIGHT ||
                          m->stage==YZ_STARTING || m->stage==YZ_REFRESH;
    if (starting && !yz_radio_neutral(r)) goto fault;
    if (!wheels(m,fb,starting || pair)) {
        why = fb->wheel_trip ? YZ_PROTECTION : YZ_WHEELS_MISSING;
        goto fault;
    }
    if (m->stage == YZ_READY) {
        if (!newer(r->stamp_ms,m->guard_ms)) goto fault;
        *s = (YzFieldState){.begin_ms=now};
        if (pair)
            for (unsigned i=0;i<4;i++) s->pair_wheels[i]=fb->encoder[i];
        m->mode=r->mode;
        m->height=r->height;
        m->stick_events=r->stick_events;
        m->lost=r->lost;
        m->pauses=r->pauses;
        yz_motion_enter(m,YZ_PREFLIGHT);
        return true;
    }
    if (m->stage==YZ_LOCKED || r->lost!=m->lost || r->stick_events!=m->stick_events ||
        (starting && r->pauses!=m->pauses)) goto fault;
    if (now-s->begin_ms >= f->total_ms || now-s->phase_begin_ms >= f->phase_ms) {
        why = YZ_TIMEOUT;
        goto fault;
    }
    const YzBatch expected = yz_field_batch(m);
    const uint8_t mask = YZ_ALL_DM;
    if (expected==YZ_BATCH_NONE || fb->receipt.kind != expected ||
        fb->receipt.stamp_ms != now-delta || fb->receipt.mask != mask) {
        why = YZ_REPLY;
        goto fault;
    }
    s->ack_mask = fb->receipt.mask;
    if (expected!=YZ_BATCH_REG) {
        why = sample(m,fb,expected!=YZ_BATCH_OFF_POLL,starting);
        if (why!=YZ_OK) goto fault;
        if (starting) {
            why = start_pose(m,fb,s->check_step==YZ_REG_ROUNDS);
            if (why!=YZ_OK) goto fault;
        }
    }
    if (pair) {
        if (expected==YZ_BATCH_OFF_POLL && s->check_step==YZ_REG_ROUNDS)
            for (unsigned i=0;i<2;i++) s->pair_tracks[i]=fb->track[i].position_rad;
        why=pair_drift(m,fb,expected!=YZ_BATCH_REG);
        if (why!=YZ_OK) goto fault;
    }
    if (expected==YZ_BATCH_CONTROL || expected==YZ_BATCH_ON_POLL) {
        for (unsigned i=0;i<4;i++) {
            s->before_off[i]=i<2 ? fb->track[i].position_rad : fb->leg[i-2].position_rad;
            s->before_off_wheels[i]=fb->encoder[i];
        }
    }
    if (!starting) return false;
    if (m->stage!=YZ_REFRESH) yz_step(&m->core,now,&(YzCommand){.stamp_ms=now},NULL);
    if (m->stage==YZ_PREFLIGHT) {
        if (++s->check_step == YZ_REG_ROUNDS+YZ_STILL_ROUNDS) {
            s->engaged = true;
            yz_motion_enter(m,YZ_STARTING);
        }
        return true;
    }
    if (m->stage==YZ_STARTING) {
        yz_motion_enter(m,YZ_REFRESH);
        return true;
    }
    yz_motion_enter(m,pair ? YZ_PAIR_WAIT : YZ_WAIT);
    for (unsigned i=0;i<2;++i) m->target[i]=s->origin[i];
    return false;
fault:
    yz_motion_abort(m,now,why);
    return true;
}

/* 仅接受进入确认状态之后的两帧。键鼠必须先放开 G 与空格，再在继续时
 * 单独按下 G。缓存按键、失稳期间按键以及消失后重现的旧许可均不可用。 */
bool yz_field_confirm(YzMotion *m, const YzRadio *r, bool steady)
{
    YzFieldState *s = &m->field;
    if (!steady || r->pauses != m->pauses)
        s->confirm_armed = false;
    /* ET08 的合法上拨中间码沿用上一帧时刻，不消费已确认的下位，
     * 也绝不能单独产生一次确认。离开上位时 pauses 已递增。 */
    if (r->sd_transition) return false;
    if (!newer(r->stamp_ms,s->phase_begin_ms) || !newer(r->stamp_ms,m->guard_ms))
        return false;
    m->guard_ms = r->stamp_ms;
    if (!steady || r->pauses != m->pauses) return false;
    if (!r->proceed) {
        s->confirm_armed = !r->confirm;
        return false;
    }
    if (r->keyboard && !r->confirm) return false;
    bool ok = s->confirm_armed;
    s->confirm_armed = false;
    return ok;
}

static bool near_pair(const float q[2], const float goal[2], float eps)
{
    return fabsf(q[0]-goal[0]) < eps && fabsf(q[1]-goal[1]) < eps;
}

void yz_field_freeze(YzMotion *m, const float q[2], YzCommand *cmd)
{
    const YzChassis *c=&m->core;
    const bool bias=(c->out.active&YZ_LEGS) && !yz_pair_unloaded(c->cfg.field.mode) &&
        (m->stage==YZ_PAIR_EXTEND || m->stage==YZ_PAIR_RETURN || m->stage==YZ_LIFT ||
         m->stage==YZ_CROSS || m->stage==YZ_SETTLE);
    cmd->capture_legs=!bias;
    for (unsigned i=0;i<2;i++) {
        m->field.frozen[i]=m->target[i]=q[i];
        if (bias) {
            /* 冻结已下发的斜坡位置，保留受载位置误差。暂停时不追远端目标。 */
            const YzLeg *l=&c->cfg.leg[i];
            m->target[i]=(c->out.leg_rad[i]-l->zero_rad)*l->dm.motor.sign;
        }
    }
}

bool yz_field_support(const YzMotion *m, const float q[2], const YzFeedback *fb, YzCommand *cmd)
{
    const YzConfig *c=&m->core.cfg;
    const YzFieldLimits *f=&c->field;
    const bool pair=f->mode==YZ_PAIR_LOAD;
    if (!pair && f->mode!=YZ_STEP_200) return true;
    cmd->support_load=pair ? (m->stage>=YZ_PAIR_EXTEND && m->stage<=YZ_PAIR_RETURN) :
                            (m->stage>=YZ_LIFT && m->stage<=YZ_SETTLE);
    cmd->freeze_support=m->paused || m->recheck_stop || m->lift_wait_tracks;
    if (!cmd->support_load) return true;
    const bool lowering=pair ? m->stage==YZ_PAIR_RETURN : m->stage==YZ_SETTLE && m->settled;
    if (lowering) {
        for (unsigned i=0;i<2;i++) {
            const float end=pair ? m->field.origin[i] : m->support[YZ_UP];
            cmd->release_support[i]=q[i]>=end-f->release_span_rad[i];
            const float effort=-c->leg[i].dm.motor.sign*fb->leg[i].torque_nm;
            if (!cmd->release_support[i] && !(effort>=f->load_min_nm[i])) return false;
        }
    }
    return true;
}

static void pair_target(YzMotion *m, const float q[2], bool outbound)
{
    const YzConfig *c = &m->core.cfg;
    const YzFieldState *s = &m->field;
    const float *start = outbound ? s->origin : s->turnaround;
    const float dir = yz_pair_direction(c->field.mode,!outbound);
    const float travel=c->field.pair_travel_rad-(outbound ? 0.f : c->field.return_margin_rad);
    const float lead = fminf(c->leg_rate_radps*c->feedback_ms*.001f, .5f*m->tune.skew_rad);
    const float left = (q[0]-start[0])*dir, right = (q[1]-start[1])*dir;
    const float slower = fminf(left,right);
    const float band = fminf(c->field.hold_drift_rad,m->tune.leg_lag_rad);
    for (unsigned i=0;i<2;++i) {
        const float actual = i ? right : left;
        float progress = fmaxf(slower+lead,actual);
        if (yz_pair_unloaded(c->field.mode)) {
            /* 空载时按各自起点算行程。领先腿只减小向前给定，不能
             * 加速追赶侧、反向拉回或清除滞后保护。 */
            const float fraction = fmaxf(0,1.f-(actual-slower)/band);
            progress = fminf(progress,actual+lead*fraction);
        }
        m->target[i] = start[i]+dir*fminf(travel, fmaxf(0.f,progress));
    }
}

/* 两腿同向回退不会产生左右角差。沿本程运动方向记录各腿走到的最远
 * 位置，暂停、履带等待和重新确认都不能覆盖已走过的峰值。 */
YzReason yz_field_check_stroke(YzMotion *m, const float q[2])
{
    const float dir=m->stage==YZ_LIFT ? -1.f :
        yz_pair_direction(m->core.cfg.field.mode,m->stage==YZ_PAIR_RETURN);
    unsigned reversed=0;
    for (unsigned i=0;i<YZ_SIDES;i++) {
        const float position=dir*q[i];
        float *peak=&m->field.stroke_peak[i];
        *peak=fmaxf(*peak,position);
        if (*peak-position>=m->core.cfg.field.hold_drift_rad) reversed|=1u<<i;
    }
    if (!reversed) return YZ_OK;
    m->lagged_dm=reversed==3 ? 0 : m->core.cfg.leg[reversed==2].dm.motor.id;
    return YZ_TRAVEL;
}

YzReason yz_pair_tick(YzMotion *m, const YzRadio *r, const YzFeedback *fb,
                      const float q[2], uint32_t dt, YzCommand *cmd)
{
    YzFieldState *s = &m->field;
    const YzFieldLimits *f = &m->core.cfg.field;
    const bool loaded = f->mode==YZ_PAIR_LOAD;
    const bool stopped = yz_field_settled(fb);
    const float tol = fminf(.005f,f->hold_drift_rad);
    const float finish[2]={s->origin[0]+f->return_margin_rad,s->origin[1]+f->return_margin_rad};
    const bool at_end = near_pair(q,s->turnaround,tol);
    const bool at_finish = near_pair(q,finish,tol);
    if (fabsf((q[0]-s->origin[0])-(q[1]-s->origin[1])) > m->tune.skew_rad)
        return YZ_SKEW;
    for (unsigned i=0;i<2;++i) {
        const float base=(m->stage==YZ_PAIR_RETURN || m->stage==YZ_PAIR_SETTLE) ?
                         finish[i] : s->origin[i];
        if (q[i]>fmaxf(base,s->turnaround[i])+f->hold_drift_rad ||
            q[i]<fminf(base,s->turnaround[i])-f->hold_drift_rad)
            return axis_fault(m,i+2,YZ_TRAVEL);
    }
    if (m->stage==YZ_PAIR_EXTEND || m->stage==YZ_PAIR_RETURN) {
        const YzReason stroke=yz_field_check_stroke(m,q);
        if (stroke!=YZ_OK) return stroke;
    }
    if (!r->proceed && !r->sd_transition) m->pauses=r->pauses;
    const bool held = r->proceed && !r->sd_transition && r->pauses==m->pauses;
    if ((m->stage==YZ_PAIR_EXTEND || m->stage==YZ_PAIR_RETURN) && !held) {
        if (!m->paused) {
            yz_field_freeze(m,q,cmd);
        }
        m->paused=true;
        s->steady_ms=0;
        if (!near_pair(q,s->frozen,f->hold_drift_rad)) return YZ_LOAD;
        yz_field_confirm(m,r,stopped);
        return YZ_OK;
    }
    if (m->paused) {
        if (!near_pair(q,s->frozen,f->hold_drift_rad)) return YZ_LOAD;
        if (!yz_field_confirm(m,r,stopped)) return YZ_OK;
        m->paused=false;
    }
    switch (m->stage) {
    case YZ_PAIR_WAIT:
        if (!near_pair(q,s->origin,f->hold_drift_rad)) return YZ_LOAD;
        if (held && !r->confirm && stopped) yz_motion_enter(m,YZ_PAIR_EXTEND);
        break;
    case YZ_PAIR_EXTEND:
        pair_target(m,q,true);
        s->steady_ms = at_end && stopped ? s->steady_ms+dt : 0;
        if (s->steady_ms>=60) {
            for (unsigned i=0;i<2;++i) s->frozen[i]=q[i];
            yz_motion_enter(m,YZ_PAIR_HOLD);
        }
        break;
    case YZ_PAIR_HOLD:
    case YZ_PAIR_CONFIRM: {
        if (!near_pair(q,s->frozen,f->hold_drift_rad)) return YZ_LOAD;
        const bool force = loaded ? yz_field_load(m,fb) : yz_field_unloaded(m,fb);
        const bool steady = at_end && stopped && force;
        s->steady_ms = steady ? s->steady_ms+dt : 0;
        if (m->stage==YZ_PAIR_HOLD) {
            if (s->steady_ms>=f->hold_ms) yz_motion_enter(m,YZ_PAIR_CONFIRM);
        } else {
            if (!steady) return YZ_LOAD;
            if (yz_field_confirm(m,r,steady)) {
                s->load_observed = loaded;
                yz_motion_enter(m,YZ_PAIR_RETURN);
            }
        }
        break;
    }
    case YZ_PAIR_RETURN:
        pair_target(m,q,false);
        if (at_finish && stopped) yz_motion_enter(m,YZ_PAIR_SETTLE);
        break;
    case YZ_PAIR_SETTLE: {
        if (!near_pair(q,finish,f->hold_drift_rad)) return YZ_LOAD;
        const bool steady = at_finish && stopped && yz_field_unloaded(m,fb);
        s->steady_ms = steady ? s->steady_ms+dt : 0;
        if (yz_field_confirm(m,r,s->steady_ms>=f->hold_ms))
            yz_motion_enter(m,YZ_DONE);
        break;
    }
    default: return YZ_INTERLOCK;
    }
    return YZ_OK;
}
