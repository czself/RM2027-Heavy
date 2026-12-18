#include "yz_record.h"
#include <math.h>

volatile YzRecord yz_step_log;
static struct {
    uint32_t seq, last, remainder, us, last_rx[2], flags, stage, reason;
    bool recording;
} timer;

/* 每拍调用，CYCCNT 约每 25.6 秒回绕一次。余数随下次差分累加。 */
static uint32_t stamp(uint32_t cyc)
{
    const uint32_t delta=cyc-timer.last;
    timer.last=cyc;
    timer.us+=delta/YZ_CLOCK_MHZ;
    timer.remainder+=delta%YZ_CLOCK_MHZ;
    if (timer.remainder>=YZ_CLOCK_MHZ) {
        ++timer.us;
        timer.remainder-=YZ_CLOCK_MHZ;
    }
    return timer.us;
}

void yz_record_leg(const YzFrame *f,uint32_t cyc)
{
    if (!timer.recording || f->id || f->bus!=1 || f->dlc!=8) return;
    const unsigned i=(f->data[0]&15u)-7u;
    if (i>=2) return;
    const uint32_t us=stamp(cyc), prev=timer.last_rx[i];
    timer.last_rx[i]=us;
    volatile YzRecord *l=&yz_step_log;
    if (prev && us-prev>l->gap_us[i]) l->gap_us[i]=us-prev;
    volatile YzLegRx *rx=&l->rx[l->frames%YZ_LEG_FRAMES];
    rx->us=us;
    for (unsigned j=0;j<8;j++) rx->bytes[j]=f->data[j];
    ++l->frames;
}

static int32_t um(float metres)
{
    return fabsf(metres)<1000.f ? (int32_t)(metres*1.e6f) : INT32_MIN;
}

void yz_record_tick(const YzMotion *m,const YzFeedback *fb,uint32_t cyc,uint32_t longest_us)
{
    volatile YzRecord *l=&yz_step_log;
    const YzFieldState *s=&m->field;
    const YzFieldLimits *cfg=&m->core.cfg.field;
    if (!timer.recording) {
        if (!cfg->mode || m->stage!=YZ_PREFLIGHT) return;
        timer.seq++;
        timer.last=cyc;
        timer.remainder=timer.us=timer.last_rx[0]=timer.last_rx[1]=0;
        timer.flags=timer.stage=timer.reason=UINT32_MAX;
        timer.recording=true;
        /* 不在控制拍内清空大数组。读取端按序号、有效条数和结束状态取数。 */
        l->magic=0;
        l->size=sizeof *l;
        l->mode=cfg->mode;
        l->serial=timer.seq;
        l->begin_ms=m->last_ms;
        l->state=YZ_RECORDING;
        l->ticks=l->events=l->frames=l->peak_us=l->missed_fd=0;
        l->axis=l->errors=l->gap_us[0]=l->gap_us[1]=l->trip=0;
        for (unsigned i=0;i<4;i++) l->watchdog[i]=cfg->watchdog[i];
        l->magic=YZ_LOG_MAGIC;
    }
    const uint32_t us=stamp(cyc);
    const uint32_t flags=s->engaged | (s->closing<<1) | (s->disabled<<2) |
        (s->stopped<<3) | (s->complete<<4) | (s->load_observed<<5) |
        (s->guide_observed<<6) | (s->rear_observed<<7) | (s->reconfirm<<8) |
        (m->paused<<9) | (s->confirm_armed<<10);
    l->elapsed_us=us;
    ++l->ticks;
    l->stage=m->stage;
    l->reason=m->reason;
    l->flags=flags;
    if (l->ticks>1 && longest_us>l->peak_us) l->peak_us=longest_us;
    if (m->lagged_dm || m->core.angle_fault_id)
        l->axis=m->lagged_dm ? m->lagged_dm : m->core.angle_fault_id;
    if (!l->trip) l->trip=(fb->dm_trip<<8) | fb->wheel_trip;
    l->missed_fd=s->missed_fd;
    if (timer.stage!=m->stage || timer.flags!=flags || timer.reason!=m->reason) {
        timer.stage=m->stage;
        timer.flags=flags;
        timer.reason=m->reason;
        if (l->events<YZ_EVENTS) {
            l->event[l->events]=(YzEvent){us,m->stage,m->reason,flags,fb->receipt.kind,
                s->ack_mask,um(m->distance_m),um(m->loaded_m)};
            ++l->events;
        } else l->errors|=1;
    }
    if (l->frames>YZ_LEG_FRAMES) l->errors|=2;
    if (us>=180000000u) l->errors|=4;
    /* 状态故障锁存时可能一直没有失能确认。冻结本次诊断，控制层
     * 仍保持锁停和后续停机核验，日志结束不会对电机下发任何指令。 */
    const bool unconfirmed=m->stage==YZ_FAULT && s->closing &&
        m->last_ms-s->phase_begin_ms>=cfg->phase_ms;
    if ((!s->engaged && m->stage!=YZ_PREFLIGHT) || unconfirmed || (l->errors&4)) {
        timer.recording=false;
        l->state=(m->stage==YZ_DONE && !m->reason && s->complete && s->stopped &&
                  !s->closing && !s->engaged && s->disabled) ? YZ_CONTROL_DONE : YZ_INTERRUPTED;
    }
}
