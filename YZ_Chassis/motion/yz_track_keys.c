#include "yz_track_keys.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum { ALL=3, MAX_LEAD=72, START_US=500000, STOP_US=2000000, STALL_US=250000 };
enum { SYNC_BEGIN=8, SYNC_STOP=32 };
/* Include one encoder/velocity code and the zero feedforward rounding.
 * The worst permitted measured speed is 68 codes from the wire reference. */
_Static_assert(47u*YTK_CRUISE_KP_RAW*(MAX_LEAD+1)+18u*YTK_KD_RAW*69u+2443u <= 2200000u,
               "cruise torque budget");
static bool elapsed(uint32_t now, uint32_t start, uint32_t span)
{
    return now-start>=span;
}
static uint32_t clock_us(const YzTrackKeys *k) { return k->io.now_us(k->io.user); }
static float clamp(float x,float low,float high)
{
    return fmaxf(low,fminf(high,x));
}
static void fault(YzTrackKeys *k,YzTrackKeyReason reason)
{
    if (!k->faulted) k->reason=reason;
    k->faulted=true;
}
static void close_tracks(YzTrackKeys *k,YzTrackKeyReason reason)
{
    if (reason!=YTK_OK) fault(k,reason);
    k->normal_release=reason==YTK_OK;
    k->index=0;
    k->neutral=k->disabled=k->still=k->restored=0;
    k->stage=YTK_CLOSING;
    k->cycle_valid=false;
}

static unsigned position_gain(unsigned op)
{
    if (op==YTK_CRUISE) return YTK_CRUISE_KP_RAW;
    return op==YTK_MOVE ? YTK_KP_RAW : 0;
}

/* Taper only an advancing cruise command above 0.49 rad/s. Use the fresh
 * speed poll, not the preceding setpoint. At high speed the motor's own
 * damping remains active. Never pull the target past the measured position. */
static unsigned cruise_target(YzTrackKeys *k,unsigned i,unsigned target)
{
    const int forward=i ? k->speed[i] : 4095-k->speed[i];
    const int sign=i ? 1 : -1;
    const int lead=sign*((int)target-k->position[i]);
    /* A fast sample removes lead immediately. A subsequent low speed
     * sample restores at most four trimmed codes per control cycle. */
    const int excess=forward>2081 ? forward-2081 : 0;
    int reduction=(excess*3+1)/2;
    const int previous=k->cruise_trim[i];
    if (reduction<previous-4) reduction=previous-4;
    k->cruise_trim[i]=(uint8_t)reduction;
    if (lead<=0) return target;
    if (reduction>=lead) return k->position[i];
    return (unsigned)((int)target-sign*reduction);
}

static void packet(YzTrackKeyRequest *r,unsigned position,unsigned kp)
{
    r->lo=(position>>8)|((position&255u)<<8)|0xf07f0000u;
    r->hi=0xff070000u;
    if (kp) {
        r->lo|=(kp>>8)<<24;
        r->hi|=(kp&255u)|((YTK_KD_RAW>>4)<<8)|((YTK_KD_RAW&15u)<<20);
    }
}

bool yz_track_keys_frame(const YzTrackKeyRequest *r,unsigned *can_id,unsigned *dlc)
{
    if (!r || !can_id || !dlc || (r->id!=5 && r->id!=6)) return false;
    *can_id=r->op<=YTK_SET ? 0x7ffu : r->id;
    *dlc=r->op==YTK_GET ? 4u : 8u;
    switch (r->op) {
    case YTK_POLL: return r->lo==(0x00cc0000u|r->id) && !r->hi;
    case YTK_GET: return r->lo==(0x09330000u|r->id) && !r->hi;
    case YTK_SET: return r->lo==(0x09550000u|r->id) && (r->hi==0 || r->hi==400);
    case YTK_ENABLE: return r->lo==UINT32_MAX && r->hi==0xfcffffffu;
    case YTK_DISABLE: return r->lo==UINT32_MAX && r->hi==0xfdffffffu;
    case YTK_ZERO: case YTK_PREPARE:
        return r->lo>>16==0xf07fu && r->hi==0xff070000u;
    case YTK_MOVE: case YTK_CRUISE: {
        const unsigned kp=position_gain(r->op);
        return r->lo>>16==(0xf07fu|((kp>>8)<<8)) &&
            r->hi==(0xff070000u|(kp&255u)|((YTK_KD_RAW>>4)<<8)|((YTK_KD_RAW&15u)<<20));
    }
    default: return false;
    }
}

/* Each request has one fresh RX after TXOK. Only GET/SET use register echoes.
 * An active-status or timing mismatch always invalidates the transaction. */
static bool exchange(YzTrackKeys *k,unsigned i,unsigned op,unsigned value,
                     bool active,bool cleanup)
{
    const uint32_t begin=clock_us(k);
    YzTrackKeyRequest req={.id=(uint8_t)(i+5),.op=(uint8_t)op,.deadline_us=begin+YTK_REPLY_US};
    if (i>1) return false;
    if (!cleanup && !k->io.service(k->io.user)) {fault(k,YTK_EXCHANGE);return false;}
    switch (op) {
    case YTK_POLL: req.lo=0x00cc0000u|req.id;break;
    case YTK_GET: req.lo=0x09330000u|req.id;break;
    case YTK_SET: req.lo=0x09550000u|req.id;req.hi=value;break;
    case YTK_ENABLE: case YTK_DISABLE:
        req.lo=UINT32_MAX;req.hi=op==YTK_ENABLE ? 0xfcffffffu : 0xfdffffffu;break;
    case YTK_CRUISE: case YTK_MOVE: case YTK_ZERO: case YTK_PREPARE: {
        const unsigned kp=position_gain(op);
        if (value>65535 || !k->rx_us[i] ||
            elapsed(begin,k->rx_us[i],YTK_FEEDBACK_US)) {
            fault(k,YTK_TIMING);return false;
        }
        if (kp) {
            const unsigned error=(unsigned)abs((int)value-(int)k->position[i]);
            const unsigned speed=k->speed[i]>2047 ? k->speed[i]-2047 : 2047-k->speed[i];
            const unsigned bound=47u*kp*(error+1)+18u*YTK_KD_RAW*(speed+1)+2443u;
            if (error>MAX_LEAD || bound>2200000u) {fault(k,YTK_POSITION);return false;}
        }
        packet(&req,value,kp);
        if (k->rx_us[i]+YTK_FEEDBACK_US-begin<YTK_REPLY_US)
            req.deadline_us=k->rx_us[i]+YTK_FEEDBACK_US;
        break;
    }
    default: return false;
    }
    unsigned addr,dlc;
    YzTrackKeyReply out={0};
    if (!yz_track_keys_frame(&req,&addr,&dlc) ||
        !k->io.exchange(k->io.user,&req,&out) ||
        out.tx_us-begin>=YTK_REPLY_US || out.rx_us-out.tx_us==0 ||
        out.rx_us-begin>=YTK_REPLY_US ||
        (int32_t)(out.tx_us-req.deadline_us)>=0) {
        fault(k,YTK_EXCHANGE);return false;
    }
    if (op==YTK_GET || op==YTK_SET) {
        const bool bootstrap=op==YTK_GET && value==UINT32_MAX;
        if (out.lo!=req.lo || (bootstrap ? (out.hi!=0 && out.hi!=400) : out.hi!=value)) {
            fault(k,YTK_WATCHDOG);return false;
        }
        if (bootstrap && out.hi==400) k->changed|=1u<<i;
        return true;
    }
    if ((out.lo&255u)!=(req.id|(active ? 16u : 0u))) {
        fault(k,YTK_STATUS);return false;
    }
    if (op==YTK_POLL && k->rx_us[i] &&
        (k->stage==YTK_RUNNING || k->stage==YTK_STOP_CHECK) &&
        elapsed(out.rx_us,k->rx_us[i],YTK_SERVICE_GAP_US+1u)) {
        fault(k,YTK_TIMING);return false;
    }
    const unsigned pos=((out.lo>>8)&255u)*256u+((out.lo>>16)&255u);
    const unsigned speed=(out.lo>>24)*16u+((out.hi>>4)&15u);
    const unsigned torque=((out.hi&15u)<<8)|((out.hi>>8)&255u);
    const unsigned mos=(out.hi>>16)&255u,rotor=out.hi>>24;
    if (!mos || mos>=40 || !rotor || rotor>=40) {fault(k,YTK_TEMPERATURE);return false;}
    if (k->rx_us[i] && abs((int)pos-(int)k->position[i])>64) {
        fault(k,YTK_POSITION);return false;
    }
    if (!k->rx_us[i] || pos!=k->position[i]) k->last_change_us[i]=out.rx_us;
    k->position[i]=(uint16_t)pos;
    k->speed[i]=(uint16_t)speed;
    k->torque[i]=(uint16_t)torque;
    k->rx_us[i]=out.rx_us;
    if (active && op!=YTK_ZERO && op!=YTK_PREPARE) {
        if (speed<1980 || speed>2115) {fault(k,YTK_SPEED);return false;}
        if (torque<1639 || torque>2456) {fault(k,YTK_TORQUE);return false;}
    }
    return true;
}

static bool quiet(const YzTrackKeys *k,unsigned i)
{
    return k->speed[i]>=2045 && k->speed[i]<=2050 &&
           k->torque[i]>=2028 && k->torque[i]<=2067;
}

static bool left_sample(YzTrackKeys *k)
{
    return k->torque[0]>=2028 && k->torque[0]<=2067 &&
        yz_still_push(&k->stationary,k->position[0],k->speed[0]);
}

static bool polls(YzTrackKeys *k,bool active,bool cleanup)
{
    for (unsigned i=0;i<2;i++)
        if (!exchange(k,i,YTK_POLL,0,active,cleanup)) return false;
    return true;
}

static bool input(const YzRadio *r,uint32_t now)
{
    return r && r->valid && r->keyboard && r->mode==YZ_MIDDLE &&
        now-r->stamp_ms<YZ_RADIO_TIMEOUT_MS && !r->sd_transition &&
        !r->confirm && !r->extend && isfinite(r->forward) && isfinite(r->left) &&
        isfinite(r->yaw) && fabsf(r->forward)<=1 && fabsf(r->left)<=1 && fabsf(r->yaw)<=1;
}

bool yz_track_keys_init(YzTrackKeys *k,const YzTrackKeyIo *io)
{
    if (!k || !io || !io->now_us || !io->service || !io->exchange) return false;
    memset(k,0,sizeof *k);
    k->io=*io;k->stage=YTK_WAIT;k->initialized=true;
    return true;
}

static void start_check(YzTrackKeys *k,const YzRadio *r)
{
    const YzTrackKeyIo io=k->io;
    memset(k,0,sizeof *k);
    k->io=io;k->initialized=true;k->stage=YTK_PREFLIGHT;
    k->stop_us=clock_us(k);
    k->breaks=r->breaks;k->lost=r->lost;k->stick_events=r->stick_events;
}

static void stop_check(YzTrackKeys *k)
{
    if (!polls(k,false,true)) {
        k->cleanup_reason=YTK_STOP_FAILED;
        fault(k,YTK_STOP_FAILED);k->stage=YTK_FAULT;return;
    }
    if (!k->still) {
        yz_still_init(&k->stationary);
        k->range.low[1]=k->range.high[1]=k->position[1];
    }
    if (k->position[1]<k->range.low[1]) k->range.low[1]=k->position[1];
    if (k->position[1]>k->range.high[1]) k->range.high[1]=k->position[1];
    const bool good=left_sample(k) && quiet(k,1) && k->range.high[1]-k->range.low[1]<=1;
    if (good) { if (k->still<YTK_STOP_SAMPLES) k->still++; }
    else { k->still=0; yz_still_init(&k->stationary); }
    if (k->still==YTK_STOP_SAMPLES && yz_still_ready(&k->stationary)) {
        k->stage=YTK_RESTORE;k->index=0;
    }
    else if (elapsed(clock_us(k),k->stop_us,STOP_US)) {
        k->cleanup_reason=YTK_STOP_FAILED;
        fault(k,YTK_STOP_FAILED);k->stage=YTK_FAULT;
    }
}

static void cleanup_cycle(YzTrackKeys *k)
{
    if (k->stage==YTK_CLOSING) {
        /* Neutralization is attempted exactly once per enabled axis. A failed
         * neutral cannot block FD, and prevents any later automatic re-enable. */
        if (!k->index) {
            for (unsigned i=0;i<2;i++) if (k->attempted&(1u<<i)) {
                if (exchange(k,i,YTK_ZERO,k->position[i],true,true)) k->neutral|=1u<<i;
                else k->retained_target=true;
            }
        }
        for (unsigned i=0;i<2;i++) if (!(k->disabled&(1u<<i))) {
            if (exchange(k,i,YTK_DISABLE,0,false,true)) k->disabled|=1u<<i;
        }
        k->index++;
        if (k->disabled==ALL) {
            if (k->retained_target) fault(k,YTK_NEUTRAL_FAILED);
            k->stage=YTK_STOP_CHECK;k->stop_us=clock_us(k);k->still=0;
            yz_still_init(&k->stationary);
        } else if (k->index>=3) {k->cleanup_reason=YTK_STOP_FAILED;fault(k,YTK_STOP_FAILED);k->stage=YTK_FAULT;}
    } else if (k->stage==YTK_STOP_CHECK) stop_check(k);
    else if (k->stage==YTK_RESTORE) {
        const unsigned i=k->index;
        if ((k->changed&(1u<<i)) &&
            (!exchange(k,i,YTK_SET,0,false,true) || !exchange(k,i,YTK_GET,0,false,true))) {
            k->cleanup_reason=YTK_WATCHDOG;
            fault(k,YTK_WATCHDOG);k->stage=YTK_FAULT;return;
        }
        k->restored|=1u<<i;
        if (++k->index==2) k->stage=k->faulted ? YTK_FAULT : YTK_STOPPED;
    }
}

/* Positive skew means the right shaft is ahead. Measure only continuous
 * straight travel from one pair of fresh polls, in either direction. */
static int straight_skew(YzTrackKeys *k,float forward,float turn)
{
    int dir=(turn!=0.f || forward==0.f) ? 0 : (forward>0.f ? 1 : -1);
    if (dir!=k->straight.direction) {
        k->straight.direction=(int16_t)dir;
        for (unsigned i=0;i<2;i++) k->straight.start[i]=k->position[i];
    }
    int left=(int)k->straight.start[0]-k->position[0];
    int right=(int)k->position[1]-k->straight.start[1];
    return dir*(right-left);
}

void yz_track_keys_tick(YzTrackKeys *k,const YzRadio *r,uint32_t now_ms)
{
    if (!k || !k->initialized) return;
    const bool valid=input(r,now_ms);
    const uint32_t now=clock_us(k);
    bool closing=k->stage==YTK_CLOSING || k->stage==YTK_STOP_CHECK || k->stage==YTK_RESTORE;
    if (k->stage==YTK_WAIT || k->stage==YTK_FAULT || k->stage==YTK_STOPPED) {
        /* A failed/unfinished cleanup is not cleared by a keyboard frame. */
        const bool unresolved=k->retained_target ||
            ((k->changed || k->attempted) &&
             (k->disabled!=ALL || k->still!=YTK_STOP_SAMPLES || k->restored!=ALL));
        if (unresolved) return;
        if (valid && !r->enabled && yz_radio_neutral(r)) {
            k->off_seen=true;k->stage=YTK_WAIT;
        } else if (valid && r->enabled && yz_radio_neutral(r) &&
                   (k->off_seen || (k->stage==YTK_STOPPED && k->normal_release))) {
            start_check(k,r);
        } else return;
        if (k->stage==YTK_WAIT) return;
    }
    if (!closing && (!valid || !r->enabled || r->breaks!=k->breaks || r->lost!=k->lost)) {
        if (k->changed || k->attempted) close_tracks(k,YTK_INPUT);
        else {fault(k,YTK_INPUT);k->stage=YTK_FAULT;}
        closing=k->stage==YTK_CLOSING;
    }
    if (!closing && k->stage==YTK_PREFLIGHT &&
        (!yz_radio_neutral(r) || r->stick_events!=k->stick_events)) {
        fault(k,YTK_INPUT);k->stage=YTK_FAULT;return;
    }
    if (!closing && (k->stage==YTK_RUNNING || k->stage==YTK_CONFIGURE || k->stage==YTK_ENABLING) &&
        !r->proceed) {close_tracks(k,YTK_OK);closing=true;}
    if (k->stage==YTK_FAULT) return;
    if (k->cycle_valid && !elapsed(now,k->last_cycle_us,YTK_PERIOD_US)) return;
    if (!closing && k->stage==YTK_RUNNING && k->cycle_valid &&
        elapsed(now,k->last_cycle_us,YTK_SERVICE_GAP_US+1u)) {
        close_tracks(k,YTK_TIMING);closing=true;
    }
    const uint32_t dt=k->cycle_valid ? now-k->last_cycle_us : YTK_PERIOD_US;
    k->cycle_valid=true;k->last_cycle_us=now;
    if (closing) {cleanup_cycle(k);return;}
    if (k->stage==YTK_PREFLIGHT) {
        if (!k->input_seen) {
            if (!exchange(k,0,YTK_GET,UINT32_MAX,false,false) ||
                !exchange(k,1,YTK_GET,UINT32_MAX,false,false))
                goto failed;
            k->input_seen=true;return;
        }
        if (!polls(k,false,false)) goto failed;
        for (unsigned i=0;i<2;i++) {
            if (!k->got_origin) {
                k->origin[i]=k->range.low[i]=k->range.high[i]=k->position[i];
                k->target[i]=k->position[i];
            }
            if (k->position[i]<k->range.low[i]) k->range.low[i]=k->position[i];
            if (k->position[i]>k->range.high[i]) k->range.high[i]=k->position[i];
            if (i && (!quiet(k,i) || k->range.high[i]-k->range.low[i]>1)) {
                fault(k,YTK_PREFLIGHT_FAULT);goto failed;
            }
        }
        if (!left_sample(k)) {fault(k,YTK_PREFLIGHT_FAULT);goto failed;}
        k->got_origin=true;
        if (k->samples<YTK_PREFLIGHT_SAMPLES) ++k->samples;
        if (k->samples==YTK_PREFLIGHT_SAMPLES && yz_still_ready(&k->stationary)) {
            /* A previous interrupted run can leave our temporary RID9=400.
             * Recover it only after disabled-state proof, without any FC. */
            if (k->changed) close_tracks(k,YTK_OK);
            else {
                for (unsigned i=0;i<2;i++)
                    if (!exchange(k,i,YTK_PREPARE,k->position[i],false,false)) goto failed;
                k->stage=YTK_READY;
            }
        }
        else if (elapsed(clock_us(k),k->stop_us,START_US)) {fault(k,YTK_PREFLIGHT_FAULT);goto failed;}
    } else if (k->stage==YTK_READY) {
        if (!polls(k,false,false)) goto failed;
        for (unsigned i=0;i<2;i++) {
            if (i && (!quiet(k,i) || abs((int)k->position[i]-(int)k->origin[i])>1)) {
                fault(k,YTK_PREFLIGHT_FAULT);goto failed;
            }
            k->target[i]=k->position[i];
        }
        if (!left_sample(k)) {fault(k,YTK_PREFLIGHT_FAULT);goto failed;}
        if (r->proceed && yz_still_ready(&k->stationary)) {
            k->index=0;k->stage=YTK_CONFIGURE;k->stop_us=clock_us(k);
        }
    } else if (k->stage==YTK_CONFIGURE) {
        const unsigned i=k->index;
        k->changed|=1u<<i;
        if (!exchange(k,i,YTK_SET,400,false,false) || !exchange(k,i,YTK_GET,400,false,false))
            goto failed;
        if (++k->index==2) {k->stage=YTK_ENABLING;k->index=0;}
    } else if (k->stage==YTK_ENABLING) {
        if (!k->index) {
            if (!polls(k,false,false)) goto failed;
            for (unsigned i=0;i<2;i++)
                if (i && (!quiet(k,i) || abs((int)k->position[i]-(int)k->origin[i])>1)) {
                    fault(k,YTK_PREFLIGHT_FAULT);goto failed;
                }
            if (!left_sample(k)) {fault(k,YTK_PREFLIGHT_FAULT);goto failed;}
            if (!yz_still_ready(&k->stationary)) {
                if (elapsed(clock_us(k),k->stop_us,START_US)) {fault(k,YTK_PREFLIGHT_FAULT);goto failed;}
                return;
            }
            /* Disabled zero-gain command clears any retained position target
             * before FC. This operation never enables a motor. */
            for (unsigned i=0;i<2;i++)
                if (!exchange(k,i,YTK_PREPARE,k->position[i],false,false)) goto failed;
            k->index=1;
        } else {
            for (unsigned i=0;i<2;i++) {
                k->attempted|=1u<<i;
                if (!exchange(k,i,YTK_ENABLE,0,true,false)) goto failed;
            }
            if (!polls(k,true,false)) goto failed;
            for (unsigned i=0;i<2;i++) {
                k->target[i]=k->position[i];
                k->last_change_us[i]=clock_us(k);
            }
            memset(&k->straight,0,sizeof k->straight);
            k->stage=YTK_RUNNING;
        }
    } else if (k->stage==YTK_RUNNING) {
        if (!polls(k,true,false)) goto failed;
        const float turn=clamp(r->left+r->yaw,-1,1);
        const float effort[2]={clamp(r->forward-turn,-1,1),clamp(r->forward+turn,-1,1)};
        const int skew=straight_skew(k,r->forward,turn);
        if (abs(skew)>=SYNC_STOP) {fault(k,YTK_SKEW);goto failed;}
        /* Only unmodified keyboard W. Keep the original hold, reverse,
         * differential, Ctrl and Shift profiles. */
        const bool cruise=r->forward==.6f && r->left==0.f && r->yaw==0.f;
        for (unsigned i=0;i<2;i++) {
            const float sign=i ? 1.f : -1.f;
            const int ahead=i ? skew : -skew;
            const float scale=ahead<=SYNC_BEGIN ? 1.f :
                (float)(SYNC_STOP-ahead)/(SYNC_STOP-SYNC_BEGIN);
            /* Maximum reference rate is 0.75 rad/s. Each target stays within
             * the checked wire-force envelope of the latest independent poll. */
            /* On cruise limit the leading side's stored error below rather
             * than accumulating a second speed reduction on every tick. */
            k->target[i]+=sign*effort[i]*.75f*(65535.f/25.f)*dt*.000001f*(cruise ? 1.f : scale);
            k->target[i]=clamp(k->target[i],k->position[i]-MAX_LEAD,k->position[i]+MAX_LEAD);
            /* Bleed off already accumulated forward error on the leading
             * shaft. Never increase the trailing command or reverse to sync. */
            if (ahead>SYNC_BEGIN) {
                const float dir=sign*k->straight.direction;
                if (dir*(k->target[i]-k->position[i])>scale*MAX_LEAD)
                    k->target[i]=k->position[i]+dir*scale*MAX_LEAD;
            }
            if (k->target[i]<64 || k->target[i]>65471) {fault(k,YTK_POSITION);goto failed;}
            const unsigned target=(unsigned)(k->target[i]+.5f);
            /* Before the first direction command the captured enable position
             * can settle on the adjacent code. Once commanded, a pause with
             * any residual error must not renew the response window. */
            const int error=abs((int)target-(int)k->position[i]);
            if (effort[i]!=0.f) k->straight.demanded[i]=true;
            else if (quiet(k,i) && (error==0 || (error==1 && !k->straight.demanded[i])))
                k->last_change_us[i]=k->rx_us[i];
            if (fabsf(effort[i])>.05f && error>8 &&
                elapsed(clock_us(k),k->last_change_us[i],STALL_US)) {
                k->stalled_id=(uint8_t)(5+i);
                fault(k,YTK_STALLED);goto failed;
            }
            /* Keep the stall check on the untrimmed demand. The wire checks
             * in exchange use the actual, potentially smaller command. */
            if (!cruise) k->cruise_trim[i]=0;
            const unsigned wire=cruise ? cruise_target(k,i,target) : target;
            if (wire<64 || wire>65471) {fault(k,YTK_POSITION);goto failed;}
            if (!exchange(k,i,cruise ? YTK_CRUISE : YTK_MOVE,wire,true,false)) goto failed;
            k->moves[i]++;
        }
    }
    return;
failed:
    if (k->changed || k->attempted) close_tracks(k,k->reason==YTK_OK ? YTK_EXCHANGE : k->reason);
    else {fault(k,k->reason==YTK_OK ? YTK_PREFLIGHT_FAULT : k->reason);k->stage=YTK_FAULT;}
}

uint32_t yz_track_keys_status(const YzTrackKeys *k)
{
    return k ? (uint32_t)k->stage|((uint32_t)k->reason<<8) : (uint32_t)YTK_FAULT;
}
