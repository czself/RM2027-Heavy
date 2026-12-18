#include "track_pair.h"

/* Level zero retains the measured approach gains. Subsequent damping
 * codes follow the single-axis bench curve, quantized before use. */
static const uint16_t damping[]={
    491,668,732,791,845,897,945,992,1036,1078,1119,1158,1196,
    1233,1269,1304,1338,1371,1403,1435,1465,1496,1525,1554,1583
};
enum { LEVELS=sizeof(damping)/sizeof(*damping), KP_BASE=327, KP_STEP=82 };
static unsigned stiffness(unsigned level) { return KP_BASE+KP_STEP*level; }
typedef struct {
    TrackIO *io;
    unsigned rx[2], position[2], speed[2], deadline;
    unsigned level[2], quiet[2];
    unsigned edge_steps[2];
    unsigned catchup[2];
    bool edge_dip[2];
    int travel[2], previous[2], older[2];
    bool check_noise, noise_seen;
} State;

/* Upper estimate at the sampled state in micro-Nm, including an extra
 * position and speed code and the nonzero MIT midpoint feedforward. */
static bool fits(unsigned level,int err,unsigned speed)
{
    if (level>=LEVELS || err < -16 || err>96 || speed<1994 || speed>2101) return false;
    unsigned dp=(unsigned)(err<0?-err:err)+1u;
    unsigned dv=(speed>2047?speed-2047:2047-speed)+1u;
    unsigned bound=47u*stiffness(level)*dp+18u*damping[level]*dv+2443u;
    return bound<=(level ? 1150000u : 2200000u);
}

static bool schedule(State *s,unsigned i,unsigned goal)
{
    int err=(int)goal-s->travel[i];
    unsigned level=s->level[i], v=s->speed[i];
    /* The two drives have opposite encoder polarity. During slow tracking
     * require actual forward progress in two fresh intervals. This does
     * not change the stationary, fault, or arrival thresholds. */
    unsigned forward=i ? v : 4095u-v;
    int step=s->travel[i]-s->previous[i], prior=s->previous[i]-s->older[i];
    bool creeping=forward>=2051 && forward<=2054 && step>=0 && step<=1 &&
                  prior>=0 && prior<=1 && step+prior>0;
    /* V4 cut off correction exactly at 88. Only a measured fall back
     * across the lower boundary earns a correction on re-entry. Never
     * raise gains on a shaft which simply holds the boundary. */
    if (goal==TP_TARGET && err==9 && s->previous[i]==TP_TARGET-8)
        s->edge_dip[i]=true;
    if (goal!=TP_TARGET || err<8 || err>9) s->edge_dip[i]=false;
    bool edge=err==8 && s->edge_dip[i] && s->edge_steps[i]<2;
    s->older[i]=s->previous[i];
    s->previous[i]=s->travel[i];
    if (goal==TP_TARGET && (err>8 || edge) && s->travel[i]-s->travel[1-i]<8 &&
        ((v>=2045 && v<=2050) || creeping)) {
        if (++s->quiet[i]>=2) {
            s->quiet[i]=0;
            if (level+1<LEVELS && fits(level+1,err,v)) {
                level++;
                if (edge) s->edge_steps[i]++;
                s->edge_dip[i]=false;
                /* Reuse this qualifying observation in the next pair
                 * only on a slowly advancing, trailing shaft. */
                if (err>=10 && err<=24 && s->travel[1-i]-s->travel[i]>=4 &&
                    step==1 && prior>=0 && prior<=1 && s->catchup[i]<3) {
                    s->quiet[i]=1;
                    s->catchup[i]++;
                }
            }
        }
    } else s->quiet[i]=0;
    if (err<0) level=0;
    while (level && !fits(level,err,v)) level--;
    s->level[i]=level;
    return fits(level,err,v);
}

bool tp_frame(const TrackRequest *r, unsigned *addr, unsigned *dlc)
{
    if (r->id!=5 && r->id!=6) return false;
    *addr=r->op<=TP_SET ? 0x7ff : r->id;
    *dlc=r->op==TP_GET ? 4 : 8;
    switch (r->op) {
    case TP_POLL: return r->lo==(0xcc0000u|r->id) && !r->hi;
    case TP_GET: return r->lo==(0x09330000u|r->id) && !r->hi;
    case TP_SET: return r->lo==(0x09550000u|r->id) && (!r->hi || r->hi==400);
    case TP_ENABLE: return r->lo==UINT32_MAX && r->hi==0xfcffffffu;
    case TP_DISABLE: return r->lo==UINT32_MAX && r->hi==0xfdffffffu;
    case TP_ZERO: return (r->lo>>16)==0xf07fu && r->hi==0xff070000u;
    case TP_MOVE: {
        unsigned kp=((r->lo>>24)&15u)*256+(r->hi&255u);
        if (kp<KP_BASE || (kp-KP_BASE)%KP_STEP) return false;
        unsigned level=(kp-KP_BASE)/KP_STEP;
        if (level>=LEVELS) return false;
        unsigned kd=damping[level];
        return (r->lo>>16)==(0xf07fu|((kp>>8)<<8)) &&
            r->hi==((kp&255u)|((kd>>4)<<8)|(((kd&15u)*16+7)<<16)|0xff000000u);
    }
    default: return false;
    }
}

static bool send(State *s,unsigned i,unsigned op,unsigned value)
{
    volatile TrackLog *l=s->io->log;
    if (i>1 || l->count>=TP_CAP) return false;
    TrackRequest r={.id=5+i,.op=op,.deadline=s->deadline};
    switch (op) {
    case TP_POLL: r.lo=0xcc0000u|r.id; break;
    case TP_SET: r.lo=0x09550000u|r.id; r.hi=value; break;
    case TP_GET: r.lo=0x09330000u|r.id; break;
    case TP_ENABLE: case TP_DISABLE:
        r.lo=UINT32_MAX; r.hi=op==TP_ENABLE ? 0xfcffffffu : 0xfdffffffu; break;
    case TP_ZERO: case TP_MOVE:
        if (value>65535 || !s->rx[i] || s->io->now()-s->rx[i]>=4000) return false;
        r.lo=(value>>8)|((value&255u)<<8)|0xf07f0000u;
        r.hi=0xff070000u;
        if (op==TP_MOVE) {
            if (!s->deadline || l->attempted!=3) return false;
            int goal=((int)value-(int)l->origin[i])*(i?1:-1);
            int err=goal-s->travel[i];
            unsigned level=s->level[i];
            if (goal<0 || goal>TP_TARGET || (level && goal!=TP_TARGET) ||
                !fits(level,err,s->speed[i])) return false;
            unsigned kp=stiffness(level), kd=damping[level];
            r.lo|=(kp>>8)<<24;
            r.hi|=(kp&255u)|((kd>>4)<<8)|((kd&15u)<<20);
        }
        if (!r.deadline || r.deadline-s->rx[i]>4000) r.deadline=s->rx[i]+4000;
        break;
    default: return false;
    }
    volatile TrackEvent *e=&l->events[l->count++];
    *e=(TrackEvent){.id=r.id,.op=op,.lo=r.lo,.hi=r.hi,.submit=s->io->now()};
    unsigned addr,dlc;
    if (!tp_frame(&r,&addr,&dlc) || !s->io->send(&r,e) ||
        e->tx<e->submit || e->rx<=e->tx || e->rx-e->submit>=1800) return false;
    if (op==TP_GET || op==TP_SET)
        return (e->valid=e->a==r.lo && e->b==value)!=0;
    unsigned active=(op==TP_ENABLE || op==TP_MOVE || op==TP_ZERO ||
                     (op==TP_POLL && s->deadline));
    if ((e->a&255)!=(r.id|(active<<4))) return false;
    e->valid=1;
    if (op==TP_DISABLE || op==TP_ZERO) return true;
    unsigned v=(e->a>>24)*16+((e->b>>4)&15),t=((e->b&15)<<8)|((e->b>>8)&255);
    unsigned mos=(e->b>>16)&255,rotor=e->b>>24;
    s->position[i]=((e->a>>8)&255)*256+((e->a>>16)&255);
    s->travel[i]=((int)s->position[i]-(int)l->origin[i])*(i?1:-1);
    s->speed[i]=v;
    s->rx[i]=e->rx;
    if (!mos || !rotor || mos>=40 || rotor>=40) return false;
    if (active)
        return v>=1994 && v<=2101 && t>=1639 && t<=2456 &&
               s->travel[i]>-2 && s->travel[i]<128;
    if (t<2028 || t>2067) return false;
    if (v>=2045 && v<=2050) return true;
    /* Only during the first half of the initial disabled polls. The caller
     * also checks position on both sides of this isolated sample. */
    if (s->check_noise && i==0 && op==TP_POLL && !l->changed && !l->attempted &&
        !s->noise_seen && (v==2044 || v==2051)) {
        s->noise_seen=true;
        return true;
    }
    return false;
}

static bool wait_until(State *s,unsigned at)
{
    while (s->io->now()<at)
        if (!s->io->service()) return false;
    return s->io->service();
}

/* Both references refer to forward travel, regardless of encoder polarity.
 * Use one common sample pair. With shared goals a skew can freeze the
 * slower motor even when its own lag is inside the allowed envelope. */
bool tp_advance(unsigned goal[2],const int travel[2])
{
    unsigned next[2];
    for (unsigned i=0;i<2;i++) {
        if (travel[i]<=-2 || travel[i]>=128 || goal[i]>TP_TARGET || goal[i]%4) return false;
    }
    for (unsigned i=0;i<2;i++) {
        const int lead=travel[i]-travel[1-i];
        if (lead>=32 || lead<=-32) return false;
        next[i]=goal[i];
        /* Inertia can carry the leading shaft past its held reference. Allow
         * the reference to catch up to that measurement, without commanding
         * a reverse stroke or preventing the other side from advancing. */
        if ((lead<8 || travel[i]>(int)goal[i]) && goal[i]<TP_TARGET && (int)goal[i]-travel[i]<=72 &&
            goal[i]<goal[1-i]+32) next[i]+=4;
    }
    goal[0]=next[0];
    goal[1]=next[1];
    return true;
}

static unsigned run(State *s,bool powered)
{
    volatile TrackLog *l=s->io->log;
    for (unsigned i=0;i<2;i++)
        if (!send(s,i,TP_GET,0)) return TP_PREFLIGHT;
    /* Require consecutive stationary replies. Exercise the real bus at four
     * exchanges/period before a temporary write or an enable is possible. */
    int low=0,high=0,previous=0;
    bool bracket=false;
    for (unsigned n=0;n<16;n++) {
        unsigned start=s->io->now();
        for (unsigned j=0;j<4;j++) {
            unsigned i=j&1;
            s->check_noise=(i==0 && n<8 && (n || j));
            bool seen=s->noise_seen;
            bool ok=send(s,i,TP_POLL,0);
            s->check_noise=false;
            if (!ok || s->travel[i]<-1 || s->travel[i]>1) return TP_PREFLIGHT;
            if (i==0) {
                int p=s->travel[0];
                if (p<low) low=p;
                if (p>high) high=p;
                bool spike=!seen && s->noise_seen;
                if (high-low>1 || ((spike || bracket) && p!=previous)) return TP_PREFLIGHT;
                bracket=spike;
                previous=p;
            }
        }
        if (s->io->now()-start>=TP_PERIOD || !wait_until(s,start+TP_PERIOD)) return TP_BUS;
    }
    if (!powered) return TP_PASSIVE;
    for (unsigned i=0;i<2;i++) {
        l->changed|=1u<<i;
        if (!send(s,i,TP_SET,400) || !send(s,i,TP_GET,400)) return TP_BUS;
    }
    for (unsigned i=0;i<2;i++)
        if (!send(s,i,TP_POLL,0) || s->travel[i]<-1 || s->travel[i]>1) return TP_PREFLIGHT;
    l->started=s->io->now();
    s->deadline=l->started+TP_DURATION;
    for (unsigned i=0;i<2;i++) {
        l->attempted|=1u<<i;
        s->rx[i]=0;
        if (!send(s,i,TP_ENABLE,0)) return TP_STATUS;
    }
    unsigned goal[2]={0}, stuck_since[2]={0}, last_poll[2]={0};
    int anchor[2]={0};
    for (unsigned n=0;n<TP_DURATION/TP_PERIOD;n++) {
        unsigned start=s->io->now();
        if (start+TP_PERIOD>s->deadline) return TP_TIMEOUT;
        for (unsigned i=0;i<2;i++) {
            if (!send(s,i,TP_POLL,0)) return TP_STATUS;
            if (last_poll[i] && s->rx[i]-last_poll[i]>4000) return TP_BUS;
            last_poll[i]=s->rx[i];
        }
        int a=s->travel[0],b=s->travel[1];
        unsigned skew=(unsigned)(a>b ? a-b : b-a);
        if (skew>l->peak_skew) l->peak_skew=skew;
        if (skew>=32) return TP_SKEW;
        /* At the terminal reference, stop if either shaft stays within one
         * code for 96 ms outside the goal window. Never integrate up torque. */
        for (unsigned i=0;i<2;i++) {
            const int pos=s->travel[i];
            if (goal[i]!=TP_TARGET || (pos>=TP_TARGET-8 && pos<=TP_TARGET+8)) {
                stuck_since[i]=0;
            } else if (!stuck_since[i] || pos<anchor[i]-1 || pos>anchor[i]+1) {
                anchor[i]=pos;
                stuck_since[i]=s->rx[i];
            } else if (s->rx[i]-stuck_since[i]>=96000) return TP_NO_PROGRESS;
        }
        bool reached=goal[0]==TP_TARGET && goal[1]==TP_TARGET;
        for (unsigned i=0;i<2;i++)
            if (s->travel[i]<TP_TARGET-8 || s->travel[i]>TP_TARGET+8 ||
                s->speed[i]<2045 || s->speed[i]>2050) reached=false;
        l->goal_count=reached ? l->goal_count+1 : 0;
        if (l->goal_count>=16) return TP_GOAL;
        if (!tp_advance(goal,s->travel)) return TP_BOUND;
        /* Decide both levels from the same two polls before either command. */
        for (unsigned i=0;i<2;i++) {
            unsigned before=s->level[i];
            if (!schedule(s,i,goal[i])) return TP_BOUND;
            if (s->level[i]!=before) l->goal_count=0;
        }
        for (unsigned j=0;j<2;j++) {
            unsigned i=(n+j)&1;
            unsigned p=i ? l->origin[i]+goal[i] : l->origin[i]-goal[i];
            if (!send(s,i,TP_MOVE,p)) return TP_BOUND;
        }
        l->cycles++;
        if (s->io->now()-start>=TP_PERIOD || !wait_until(s,start+TP_PERIOD)) return TP_BUS;
    }
    return TP_TIMEOUT;
}

/* Passive observations only, after both disable acknowledgements. Reserve
 * space for every active cycle, both zeroes, six FD attempts and RID9 I/O. */
enum { STOP_PAIRS=96 };
_Static_assert(74+4*(TP_DURATION/TP_PERIOD)+2+6+2*STOP_PAIRS+4<=TP_CAP,
               "insufficient room for shutdown");
static void finish(State *s)
{
    volatile TrackLog *l=s->io->log;
    s->deadline=0;
    l->stopped=s->io->now();
    for (unsigned i=0;i<2;i++)
        if ((l->attempted&(1u<<i)) && send(s,i,TP_ZERO,s->position[i])) l->neutral|=1u<<i;
    /* Attempt both disables before retrying either. No polls before both ACKs. */
    for (unsigned n=0;n<3;n++)
        for (unsigned i=0;i<2;i++)
            if ((l->attempted&~l->disabled&(1u<<i)) && send(s,i,TP_DISABLE,0)) l->disabled|=1u<<i;
    if (l->attempted!=l->disabled || !l->changed) return;
    unsigned low[2]={65535,65535},high[2]={0,0};
    for (unsigned n=0;n<STOP_PAIRS && l->still<16;n++) {
        if (!wait_until(s,s->io->now()+TP_PERIOD)) return;
        bool quiet=true;
        for (unsigned i=0;i<2;i++) {
            unsigned old=s->rx[i];
            bool ok=send(s,i,TP_POLL,0);
            if (s->rx[i]==old) return;
            unsigned p=s->position[i];
            if (p<low[i]) low[i]=p;
            if (p>high[i]) high[i]=p;
            if (!ok || high[i]-low[i]>1) quiet=false;
        }
        l->still=quiet?l->still+1:0;
        if (!quiet) for (unsigned i=0;i<2;i++) low[i]=high[i]=s->position[i];
    }
    if (l->still!=16) return;
    for (unsigned i=0;i<2;i++)
        if ((l->changed&(1u<<i)) && send(s,i,TP_SET,0) && send(s,i,TP_GET,0))
            l->restored|=1u<<i;
}

bool tp_run(TrackIO *io,const unsigned origin[2],bool powered)
{
    volatile TrackLog *l=io->log;
    l->magic=l->count=l->changed=l->attempted=l->neutral=l->disabled=l->still=0;
    l->restored=l->started=l->stopped=l->peak_skew=l->goal_count=l->cycles=0;
    l->reason=TP_PREFLIGHT;
    State s={.io=io};
    for (unsigned i=0;i<2;i++) l->origin[i]=origin[i];
    if (origin[0]>=256 && origin[0]<=65279 && origin[1]>=256 && origin[1]<=65279)
        l->reason=run(&s,powered);
    finish(&s);
    l->magic=0x54503536u;
    return powered ? l->reason==TP_GOAL && l->neutral==3 && l->disabled==3 &&
                     l->still==16 && l->restored==3 : l->reason==TP_PASSIVE;
}
