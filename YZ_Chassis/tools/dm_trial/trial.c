#include "trial.h"
#include "yz_motion.h"
#include <math.h>
#include <string.h>

static DM_MITRangeTypeDef range_for(unsigned id)
{
    return id < 7 ? (DM_MITRangeTypeDef){12.5f,30,10} : (DM_MITRangeTypeDef){12.5f,10,28};
}

static bool limits_ok(const DmTrialLimits *c)
{
    if (!c || c->id < 5 || c->id > 8 || !c->timeout_raw || !c->temp_limit ||
        (c->direction != -1 && c->direction != 1)) return false;
    const DM_MITRangeTypeDef r = range_for(c->id);
    return c->duration_ms > YZ_TICK_MS && c->duration_ms < YZ_RADIO_TIMEOUT_MS &&
        c->lower > -r.PositionMaxRad && c->upper < r.PositionMaxRad &&
        c->travel > 2*r.PositionMaxRad/65535 && c->upper-c->lower > c->travel &&
        c->max_speed > 0 && c->max_speed < r.VelocityMaxRadps &&
        c->trip_nm > 0 && c->trip_nm < r.TorqueMaxNm &&
        c->kp >= 500.f/4095 && c->kp <= 500 && c->kd >= 5.f/4095 && c->kd <= 5;
}

static bool ready(const DmTrialLimits *c, const DmTrialInput *in, DmTrialStage stage)
{
    const bool active=stage==DM_TRIAL_STARTING || stage==DM_TRIAL_MOVING;
    const YzRadio *rc = &in->rc;
    if (!in->bus_ok || !in->wheels_still || !in->independent_stop_ok ||
        !in->timeout_verified || in->timeout_raw != c->timeout_raw ||
        !rc->valid || in->now-rc->stamp_ms >= YZ_RADIO_TIMEOUT_MS ||
        (rc->sd_transition && (stage!=DM_TRIAL_WAIT_HOLD || rc->proceed)) ||
        rc->forward || rc->left || rc->yaw || rc->extend ||
        rc->sb_position != YZ_DOWN || rc->height != YZ_DOWN) return false;
    for (unsigned i=0; i<4; ++i) {
        const YzSample *s = &in->motor[i];
        const bool moving = active && i+5 == c->id;
        if (in->motor_id[i]!=i+5 || !s->valid || in->now-s->stamp_ms > YZ_TICK_MS ||
            !s->mos_temp || !s->rotor_temp || s->mos_temp>=c->temp_limit ||
            s->rotor_temp>=c->temp_limit ||
            s->dm_status != (unsigned)moving || (moving && s->fault) ||
            !isfinite(s->position_rad) || !isfinite(s->torque_nm) ||
            !(fabsf(s->speed) < (moving ? c->max_speed : .05f))) return false;
        if (i+5 == c->id && (!(s->position_rad > c->lower && s->position_rad < c->upper) ||
            fabsf(s->torque_nm) >= c->trip_nm)) return false;
    }
    return true;
}

static bool other_leg_still(DmTrial *t, const DmTrialInput *in, bool first)
{
    if (t->limits.id<7) return true;
    const unsigned other=t->limits.id==7 ? 8 : 7;
    return yz_dm_quiet_position(&t->other_leg,in->motor[other-5].position_rad,first);
}

bool dm_trial_begin(DmTrial *t, const DmTrialLimits *c, const DmTrialInput *in)
{
    if (!t || t->stage != DM_TRIAL_LOCKED || !limits_ok(c) || !in ||
        !ready(c,in,DM_TRIAL_LOCKED) || in->rc.enabled || in->rc.proceed) return false;
    *t = (DmTrial){.limits=*c, .stage=DM_TRIAL_WAIT_SA, .last=in->now,
        .breaks=in->rc.breaks, .lost=in->rc.lost, .pauses=in->rc.pauses,
        .sticks=in->rc.stick_events, .origin=in->motor[c->id-5].position_rad};
    if (!other_leg_still(t,in,true) || !yz_dm_quiet_position(&t->still,t->origin,true)) {
        t->stage=DM_TRIAL_LOCKED;
        return false;
    }
    return true;
}

static bool special(YzFrame *f, unsigned id, uint8_t op)
{
    *f = (YzFrame){.bus=1, .dlc=8, .id=id};
    memset(f->data,0xff,7);
    f->data[7]=op;
    return true;
}

static bool newer(uint32_t a, uint32_t b)
{
    return a!=b && a-b<0x80000000u;
}

static bool sent(const DmTrial *t, const YzFrame *f, uint32_t tx_ms, uint8_t op)
{
    if (!f || f->bus!=1 || f->dlc!=8 ||
        f->id<5 || f->id>8 ||
        f->id!=t->limits.id || f->data[7]!=op || tx_ms-t->last>=0x80000000u)
        return false;
    for (unsigned i=0;i<7;++i) if (f->data[i]!=0xff) return false;
    return true;
}

bool dm_trial_enable_sent(DmTrial *t, const YzFrame *f, uint32_t tx_ms)
{
    if (!t || t->stage!=DM_TRIAL_STARTING || t->enable_sent ||
        tx_ms-t->start>=YZ_TICK_MS || !sent(t,f,tx_ms,0xfc)) return false;
    t->enable_ms=tx_ms;
    t->enable_sent=true;
    return true;
}

bool dm_trial_stop_sent(DmTrial *t, const YzFrame *f, uint32_t tx_ms)
{
    if (!t || t->stage!=DM_TRIAL_STOPPING || !sent(t,f,tx_ms,0xfd)) return false;
    if (!t->stop_sent) {
        t->stop_ms=tx_ms;
        t->stop_sent=true;
    }
    return true;
}

/* 停机后仍须持续查询。16 个不同时间的低速反馈仅用于静态记录。 */
bool dm_trial_check_stop(DmTrial *t, const DmTrialInput *in)
{
    if (!t || t->stage!=DM_TRIAL_STOPPING || t->limits.id<5 || t->limits.id>8)
        return false;
    const YzSample *s=in ? &in->motor[t->limits.id-5] : NULL;
    t->still_confirmed=false;
    if (!t->stop_sent || !s || !in->bus_ok || !s->valid ||
        in->motor_id[t->limits.id-5]!=t->limits.id || s->dm_status ||
        in->now-s->stamp_ms>YZ_TICK_MS || !newer(s->stamp_ms,t->stop_ms) ||
        !isfinite(s->position_rad) || !isfinite(s->speed)) {
        t->still_samples=0;
        t->disabled_confirmed=false;
        return false;
    }
    if (!newer(s->stamp_ms,t->stamp)) return false;
    t->disabled_confirmed=true;
    if (s->stamp_ms-t->stamp>YZ_TICK_MS) t->still_samples=0;
    t->stamp=s->stamp_ms;
    if (fabsf(s->speed)>=.05f) {
        t->still_samples=0;
        return false;
    }
    if (!yz_dm_quiet_position(&t->still,s->position_rad,!t->still_samples)) {
        t->still_samples=0;
        return false;
    }
    t->still_confirmed=++t->still_samples>=16;
    return t->still_confirmed;
}

bool dm_trial_tick(DmTrial *t, const DmTrialInput *in, YzFrame *f)
{
    if (!f) return false;
    *f=(YzFrame){0};
    if (!t || t->stage==DM_TRIAL_LOCKED || t->stage==DM_TRIAL_DONE ||
        !limits_ok(&t->limits)) return false;
    const DmTrialLimits *c=&t->limits;
    const unsigned id=c->id;
    const YzSample *s=in ? &in->motor[id-5] : NULL;
    const bool active=t->stage==DM_TRIAL_STARTING || t->stage==DM_TRIAL_MOVING;
    if (t->stage==DM_TRIAL_STOPPING) {
        if (dm_trial_check_stop(t,in)) {
            t->stage=DM_TRIAL_DONE;
            return false;
        }
        return special(f,id,0xfd);
    }
    if (!in || !in->bus_ok) { t->end=DM_END_BUS; goto stop; }
    if (!in->rc.valid || in->rc.lost!=t->lost ||
        in->now-in->rc.stamp_ms>=YZ_RADIO_TIMEOUT_MS ||
        in->rc.stick_events!=t->sticks) { t->end=DM_END_INPUT; goto stop; }
    if (active && !in->rc.enabled) { t->end=DM_END_SA; goto stop; }
    if (active && (!in->rc.proceed || in->rc.sd_transition)) { t->end=DM_END_HOLD; goto stop; }
    if (!ready(c,in,t->stage) || in->now-t->last > YZ_TICK_MS ||
        (!active && !yz_dm_quiet_position(&t->still,s->position_rad,false)) ||
        !other_leg_still(t,in,false) ||
        in->rc.breaks!=t->breaks || in->rc.pauses!=t->pauses) {
        t->end=DM_END_FEEDBACK;
        goto stop;
    }
    const uint32_t delta=in->now-t->last;
    t->last=in->now;
    if (t->stage==DM_TRIAL_WAIT_SA) {
        if (in->rc.proceed) goto stop;
        if (in->rc.enabled) t->stage=DM_TRIAL_WAIT_HOLD;
        return false;
    }
    if (!in->rc.enabled) goto stop;
    if (t->stage==DM_TRIAL_WAIT_HOLD) {
        if (!in->rc.proceed) return false;
        const float end=s->position_rad+c->direction*c->travel;
        if (!(end>c->lower && end<c->upper)) goto stop;
        t->origin=s->position_rad;
        if (id>=7) t->leg_peak_code=(uint16_t)((t->origin+12.5f)*(65535.f/25.f)+.5f);
        t->stamp=s->stamp_ms;
        t->start=in->now;
        t->stage=DM_TRIAL_STARTING;
        return special(f,id,0xfc);
    }
    const uint32_t age=in->now-t->start;
    const float moved=(s->position_rad-t->origin)*c->direction;
    if (!active || !t->enable_sent ||
        !newer(s->stamp_ms,t->stamp) || !newer(s->stamp_ms,t->enable_ms)) {
        t->end=DM_END_FEEDBACK;
        goto stop;
    }
    if (moved < -25.f/65535) { t->end=DM_END_DIRECTION; goto stop; }
    if (id>=7) {
        /* 已收起一段后回落也要停。每拍只更新最远点，防止缓慢反转被分摊。 */
        const int pos=(int)((s->position_rad+12.5f)*(65535.f/25.f)+.5f);
        const int gain=(pos-(int)t->leg_peak_code)*c->direction;
        if (gain < -1) { t->end=DM_END_DIRECTION; goto stop; }
        if (gain > 0) t->leg_peak_code=(uint16_t)pos;
    }
    if (moved>=c->travel) { t->end=DM_END_TRAVEL; goto stop; }
    if (age>=c->duration_ms) { t->end=DM_END_TIME; goto stop; }
    t->stage=DM_TRIAL_MOVING;
    t->stamp=s->stamp_ms;
    const DM_MITRangeTypeDef range=range_for(id);
    float step=fminf(c->travel,c->max_speed*(float)age*.001f);
    if (id<7) {
        /* 履带跟随变慢时限制位置给定的超前量。位置项只预用一半
         * 转矩门槛。恢复只走本拍的斜坡，暂停时间仍计入点动总时限。 */
        const float lead=.5f*c->trip_nm/c->kp;
        const float next=t->track_step+c->max_speed*(float)delta*.001f;
        step=fminf(step,fminf(next,fmaxf(t->track_step,moved+lead)));
    }
    const DM_MITCommandTypeDef cmd={.PositionRad=t->origin+c->direction*step,
                                   .Kp=c->kp,.Kd=c->kd};
    /* 目标从当前轴位置起步。力矩反馈门槛不等同于硬件限流。 */
    if (fabsf(cmd.PositionRad-s->position_rad)*c->kp +
        fabsf(s->speed)*c->kd >= c->trip_nm) goto stop;
    *f=(YzFrame){.bus=1,.dlc=8,.id=id};
    if (DM_EncodeMIT(&range,&cmd,f->data)) {
        /* 量化后仍须在实测行程内。 */
        const unsigned code=((unsigned)f->data[0]<<8) | f->data[1];
        const float wire=(2.f*code/65535.f-1.f)*range.PositionMaxRad;
        const uint8_t *d=f->data;
        const float vel=(2.f*((d[2]<<4)|(d[3]>>4))/4095.f-1.f)*range.VelocityMaxRadps;
        const float kp=500.f*(((d[3]&15)<<8)|d[4])/4095.f;
        const float kd=5.f*((d[5]<<4)|(d[6]>>4))/4095.f;
        const float tau=(2.f*(((d[6]&15)<<8)|d[7])/4095.f-1.f)*range.TorqueMaxNm;
        const float bound=kp*fabsf(wire-s->position_rad)+kd*fabsf(vel-s->speed)+fabsf(tau);
        const float eq=kp>0 ? wire+(vel*kd+tau)/kp : NAN;
        if (wire>c->lower && wire<c->upper && eq>c->lower && eq<c->upper &&
            (wire-t->origin)*c->direction>=-25.f/65535 &&
            fabsf(wire-t->origin)<=c->travel && fabsf(eq-t->origin)<=c->travel &&
            kp>0 && kd>0 && fabsf(vel)<c->max_speed && bound<c->trip_nm) {
            if (id<7) t->track_step=step;
            return true;
        }
    }
stop:
    if (!t->end) t->end=DM_END_BOUND;
    if (in) t->last=in->now;
    t->stage=active ? DM_TRIAL_STOPPING : DM_TRIAL_DONE;
    return active && special(f,id,0xfd);
}
