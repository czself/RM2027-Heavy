#include "yz_link.h"
#include <math.h>
#include <string.h>

static bool zeros(const uint8_t *bytes, unsigned n)
{
    for (unsigned i=0;i<n;i++) if (bytes[i]) return false;
    return true;
}

static bool wheel(const YzFrame *f, const YzMotion *m, bool run)
{
    if (f->bus!=1 || f->id!=0x200 || f->dlc!=8) return false;
    for (unsigned i=0;i<4;i++) {
        int v = f->data[2*i]*256 + f->data[2*i+1];
        if (v>=32768) v-=65536;
        if (v!=(run ? m->core.out.current[i] : 0) ||
            fabsf((float)v)>m->core.cfg.wheel_pi.CurrentLimit) return false;
    }
    return true;
}

/* 用最终线上值和最新测量估计力矩上界。它不能代替驱动器硬件限流。 */
static bool wire(const YzFrame *f, const YzChassis *core, const YzFeedback *fb)
{
    const YzConfig *c=&core->cfg;
    const unsigned i=f->id-5;
    const uint8_t *d=f->data;
    const YzSample *s=i<2 ? &fb->track[i] : &fb->leg[i-2];
    const DM_MITRangeTypeDef *r=i<2 ? &c->track[i].range : &c->leg[i-2].dm.range;
    const float p=(2.f*(256*d[0]+d[1])/65535.f-1)*r->PositionMaxRad;
    const float v=(2.f*(16*d[2]+(d[3]>>4))/4095.f-1)*r->VelocityMaxRadps;
    const float kp=500.f*(256*(d[3]&15)+d[4])/4095.f;
    const float kd=5.f*(16*d[5]+(d[6]>>4))/4095.f;
    const float ff=(2.f*(256*(d[6]&15)+d[7])/4095.f-1)*r->TorqueMaxNm;
    const float half=r->TorqueMaxNm/4095.f;
    const float requested=i<2 ? 0 : core->out.leg_assist_nm[i-2];
    const float limit=i<2 ? 0 : c->field.assist_limit_nm[i-2];
    const float kd_req=i<2 ? c->dm.track_kd : c->dm.leg_kd;
    if (!s->valid || s->fault || s->dm_status!=1 ||
        !(kd>0 && fabsf(kd-kd_req)<=5.01f/4095.f) ||
        !(fabsf(requested)<=limit && fabsf(ff)<=fmaxf(limit,1.01f*half) &&
          fabsf(ff-requested)<=(requested ? 2.01f : 1.01f)*half) ||
        !(kp*fabsf(p-s->position_rad)+kd*fabsf(v-s->speed)+fabsf(ff) <
          c->field.torque_trip_nm[i])) return false;
    if (i<2) return kp==0 && fabsf(v)<=c->max_track_radps &&
        fabsf(v-core->out.track_radps[i])<=2.01f*r->VelocityMaxRadps/4095.f;
    if (!(kp>0 && fabsf(kp-c->dm.leg_kp)<=500.1f/4095.f &&
          fabsf(v)<=c->leg_rate_radps &&
          fabsf(v-core->out.leg_wire_radps[i-2])<=2.01f*r->VelocityMaxRadps/4095.f &&
          fabsf(p-core->out.leg_wire_rad[i-2])<=2.01f*r->PositionMaxRad/65535.f)) return false;
    const YzLeg *leg=&c->leg[i-2];
    if (-leg->dm.motor.sign*requested<0) return false;
    const float q=(p-leg->zero_rad)*leg->dm.motor.sign;
    const float equilibrium=q+leg->dm.motor.sign*(kd*v+ff)/kp;
    const float margin=c->field.clearance_rad;
    return fminf(q,equilibrium)>leg->min_rad+margin && fmaxf(q,equilibrium)<leg->max_rad-margin;
}

static bool allowed(const YzMotion *m, const YzFeedback *fb, const YzPreview *p, YzBatch kind)
{
    const bool pair=yz_pair(m->core.cfg.field.mode);
    const bool run=kind==YZ_BATCH_CONTROL;
    const bool fd=kind==YZ_BATCH_DISABLE;
    const bool fc=kind==YZ_BATCH_ENABLE;
    const bool group=!pair && (fd || fc || run);
    const unsigned count=pair && fd ? 2 : 4;
    if (kind==YZ_BATCH_NONE || !p->serial_master_zero ||
        p->count!=count+(unsigned)group || (group && !wheel(&p->frame[0],m,run))) return false;
    if ((fc || run) && (!m->field.engaged || m->field.closing)) return false;
    uint8_t used=0;
    const uint8_t order[4]={5,7,6,8};
    for (unsigned j=0; j<count; ++j) {
        const YzFrame *f=&p->frame[j+group];
        const uint8_t *d=f->data;
        const unsigned id=f->id==0x7ff ? d[0] : f->id;
        const unsigned slot=fd ? j+m->field.stop_round : j;
        const unsigned expected=fd && pair ? 7+slot%2 : order[slot%4];
        if (f->bus!=1 || id!=expected || (used & (1u<<(id-5)))) return false;
        used|=1u<<(id-5);
        const bool poll=(!fd && !fc && !run) || (pair && id<7);
        if (kind==YZ_BATCH_REG) {
            if (f->id!=0x7ff || f->dlc!=4 || d[1] || d[2]!=0x33 ||
                !d[3] || d[3]!=yz_field_rid(m->field.check_step) || !zeros(d+4,4)) return false;
        } else if (poll) {
            if (f->id!=0x7ff || f->dlc!=8 || d[1] || d[2]!=0xcc || !zeros(d+3,5)) return false;
        } else if (f->id!=id || f->dlc!=8) return false;
        else if (fc || fd) {
            if (memcmp(d,"\xff\xff\xff\xff\xff\xff\xff",7) ||
                d[7]!=(fc ? 0xfc : 0xfd)) return false;
        } else if (!wire(f,&m->core,fb)) return false;
    }
    return used==(pair && fd ? YZ_BOTH_LEGS : YZ_ALL_DM);
}

bool yz_link_begin(YzFieldLink *l, const YzMotion *m, const YzFeedback *fb,
                   const YzPreview *p, uint32_t counter)
{
    if (!l || l->phase!=YZ_LINK_IDLE || !m || !fb || !p) return false;
    const YzBatch kind=yz_field_batch(m);
    if (!allowed(m,fb,p,kind)) return false;
    *l=(YzFieldLink){.plan=*p,.request={kind,m->last_ms,0},.phase=YZ_LINK_NEXT,
                     .start=counter,.longest_us=l->longest_us};
    return true;
}

bool yz_link_expired(const YzFieldLink *l, uint32_t now, uint32_t counter)
{
    return l->phase!=YZ_LINK_IDLE && (now-l->request.stamp_ms>=YZ_TICK_MS ||
           counter-l->start>=YZ_BATCH_US*YZ_CLOCK_MHZ);
}

const YzFrame *yz_link_submit(YzFieldLink *l, uint32_t counter)
{
    if (l->phase!=YZ_LINK_NEXT || counter-l->start>=YZ_BATCH_US*YZ_CLOCK_MHZ) return NULL;
    l->submitted=counter;
    l->phase=YZ_LINK_TX;
    return &l->plan.frame[l->index];
}

static void advance(YzFieldLink *l, uint32_t counter)
{
    l->retries=0;
    if (++l->index<l->plan.count) l->phase=YZ_LINK_NEXT;
    else {
        l->phase=YZ_LINK_IDLE;
        uint32_t elapsed=(counter-l->start)/YZ_CLOCK_MHZ;
        if (elapsed>l->longest_us) l->longest_us=elapsed;
    }
}

/* bxCAN 邮箱结果低四位必须恰好是 RQCP | ALST。控制、使能、
 * 失能等一律不原帧重试。只读请求的重试仍共享原批次的截止时刻。 */
bool yz_link_arbitration(YzFieldLink *l, uint32_t flags, uint32_t counter)
{
    if (!l || flags!=5 || l->phase!=YZ_LINK_TX || l->retries>=3 ||
        counter-l->start>=YZ_BATCH_US*YZ_CLOCK_MHZ ||
        counter-l->submitted>=YZ_BATCH_US*YZ_CLOCK_MHZ ||
        l->plan.frame[l->index].id!=0x7ff) return false;
    ++l->retries;
    l->phase=YZ_LINK_NEXT;
    return true;
}

bool yz_link_tx_ok(YzFieldLink *l, uint32_t counter)
{
    if (l->phase!=YZ_LINK_TX || counter-l->start>=YZ_BATCH_US*YZ_CLOCK_MHZ ||
        counter-l->submitted==0 || counter-l->submitted>=YZ_BATCH_US*YZ_CLOCK_MHZ) return false;
    l->tx_done=counter;
    if (l->plan.frame[l->index].id==0x200) advance(l,counter);
    else l->phase=YZ_LINK_RX;
    return true;
}

void yz_link_progress_stop(YzFieldLink *l, uint32_t counter)
{
    if (l->phase==YZ_LINK_RX && l->request.kind==YZ_BATCH_DISABLE &&
        counter-l->submitted>=YZ_OFF_SLOT_US*YZ_CLOCK_MHZ)
        advance(l,counter); /* 留空应答位，本轮不能宣告失能。 */
}

static YzReason reply(YzFieldLink *l, const YzChassis *c, YzFeedback *fb,
                      const YzFrame *f, uint32_t now, uint32_t counter)
{
    if (!l || !c || !fb || !f || f->bus!=1 || f->dlc!=8 || f->id ||
        l->phase!=YZ_LINK_RX || yz_link_expired(l,now,counter) ||
        counter-l->tx_done==0 || counter-l->tx_done>=YZ_BATCH_US*YZ_CLOCK_MHZ)
        return YZ_REPLY;
    const YzFrame *sent=&l->plan.frame[l->index];
    const unsigned id=sent->id==0x7ff ? sent->data[0] : sent->id;
    const YzBatch kind=l->request.kind;
    const uint8_t *d=f->data;
    if (kind==YZ_BATCH_DISABLE && counter-l->submitted>=YZ_OFF_SLOT_US*YZ_CLOCK_MHZ)
        return YZ_REPLY;
    if (kind==YZ_BATCH_REG) {
        uint32_t value;
        memcpy(&value,d+4,4);
        if (memcmp(d,sent->data,4)) return YZ_REPLY;
        if (!yz_field_register(&c->cfg,id,d[3],value)) return YZ_PROTECTION;
    } else {
        const bool enabled=(kind==YZ_BATCH_ENABLE || kind==YZ_BATCH_ON_POLL ||
                            kind==YZ_BATCH_CONTROL) && (!yz_pair(c->cfg.field.mode) || id>=7);
        /* Master 0 的寄存器回显也以设备号开头。歧义帧直接作废。 */
        if ((d[0]&15)!=id || (d[0]==id && d[1]==0 &&
            (d[2]==0x33 || d[2]==0x55 || d[2]==0xaa))) return YZ_REPLY;
        if ((d[0]>>4)!=(unsigned)enabled) {
            if (!fb->dm_trip) fb->dm_trip=d[0];
            return YZ_DM_FAULT;
        }
        if (!yz_receive(c,fb,f,now)) return YZ_REPLY;
        if (kind==YZ_BATCH_DISABLE) fb->fd_replies|=1u<<(id-5);
    }
    l->request.mask|=1u<<(id-5);
    advance(l,counter);
    if (l->phase==YZ_LINK_IDLE && !l->rejected) fb->receipt=l->request;
    return YZ_OK;
}

YzReason yz_link_reply(YzFieldLink *l, const YzChassis *c, YzFeedback *fb,
                       const YzFrame *f, uint32_t now, uint32_t counter)
{
    const YzReason why=reply(l,c,fb,f,now,counter);
    if (why!=YZ_OK && l && fb) {
        /* 关停时仍尝试其余轴。任何错帧都会作废整批，包括首台之前
         * 混入的旧响应、末台之后才到达的重复答复。 */
        l->rejected=true;
        fb->receipt=(YzReceipt){0};
    }
    return why;
}
