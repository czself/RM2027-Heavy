#include "leg_pair.h"

/* Fixed to the post-pulse 2026-12-18 stand readings. The ordinary drive
 * profile, position loops, wheel commands and step controller are not linked. */
static const unsigned stand[2]={LP_LEFT,LP_RIGHT};
/* Left retraction is negative. Increasing its raw code towards 2047
 * reduces the command without asking the right side for more force. */
_Static_assert(LP_LEFT_FORCE>=1829 && LP_LEFT_FORCE<2047,"left retraction only");
static const unsigned force[2]={LP_LEFT_FORCE,2266},neutral[2]={2047,2048};
#ifdef YZ_LEG_LEAD_CUT
/* Only completed pairs feed the correction. The independent per-reply
 * protection below still uses every frame, including partial rounds. */
_Static_assert(LP_LEFT_FORCE+16<2047,"cut must preserve the retraction sign");
static const unsigned reduced[2]={LP_LEFT_FORCE+16,2250};
unsigned lp_leader(int difference,int speed_difference,unsigned offset)
{
    if (!offset || offset>850 || difference<=-LP_DIFF || difference>=LP_DIFF) return 0;
    if (difference>=0 && speed_difference>=9) return 1;
    if (difference<=0 && speed_difference<=-9) return 2;
    return 0;
}
#endif
static unsigned mit_lo(unsigned i)
{
    return 0xf07f0000u | ((stand[i]&255u)<<8) | (stand[i]>>8);
}
static unsigned mit_hi(unsigned t) { return ((t>>8)<<16) | ((t&255u)<<24); }

bool lp_frame(const TrackRequest *r,unsigned *addr,unsigned *dlc)
{
    if (!r || (r->id!=7 && r->id!=8)) return false;
    unsigned i=r->id-7;
    *addr=r->op<=TP_SET ? 0x7ff : r->id;
    *dlc=r->op==TP_GET ? 4 : 8;
    switch (r->op) {
    case TP_GET: return r->lo==(0x09330000u|r->id) && !r->hi;
    case TP_SET: return r->lo==(0x09550000u|r->id) && (r->hi==400 || !r->hi);
    case TP_POLL: return r->lo==(0xcc0000u|r->id) && !r->hi;
    case TP_ENABLE: return r->deadline && r->lo==UINT32_MAX && r->hi==0xfcffffffu;
    case TP_DISABLE: return !r->deadline && r->lo==UINT32_MAX && r->hi==0xfdffffffu;
    case TP_ZERO: return r->lo==mit_lo(i) && r->hi==mit_hi(neutral[i]);
    case TP_MOVE:
#ifdef YZ_LEG_LEAD_CUT
        if (r->deadline && r->lo==mit_lo(i) && r->hi==mit_hi(reduced[i])) return true;
#endif
        return r->deadline && r->lo==mit_lo(i) && r->hi==mit_hi(force[i]);
    default: return false;
    }
}

typedef struct {
    LegPairIO *io;
    unsigned last[2],deadline;
    int travel[2],peak[2];
    bool quiet[2];
#ifdef YZ_LEG_LEAD_CUT
    int forward[2];
    unsigned previous_leader,cut;
#ifdef YZ_LEG_EARLY_CUT
    unsigned move_leader,move_rx;
    int move_dv;
#endif
#endif
} Pair;

static unsigned transact(Pair *s,unsigned i,unsigned op,unsigned value,bool enabled)
{
    const LegPairIO *io=s->io;
    volatile LegPairLog *l=io->log;
    if (i>=2 || l->count>=LP_CAP) return LP_BUS;
    TrackRequest r={.id=7+i,.op=op,.deadline=s->deadline};
    switch (op) {
    case TP_GET: r.lo=0x09330000u|r.id; break;
    case TP_SET: r.lo=0x09550000u|r.id; r.hi=value; break;
    case TP_POLL: r.lo=0xcc0000u|r.id; break;
    case TP_ENABLE: r.lo=UINT32_MAX; r.hi=0xfcffffffu; break;
    case TP_DISABLE: r.lo=UINT32_MAX; r.hi=0xfdffffffu; break;
    case TP_ZERO: r.lo=mit_lo(i); r.hi=mit_hi(neutral[i]); break;
    case TP_MOVE:
        if (l->attempted!=3 || l->changed!=3 || !s->deadline ||
            l->moves[i]>=LP_DURATION/LP_PERIOD ||
            l->moves[0]!=l->moves[1]+i) return LP_TRIP;
        for (unsigned j=0;j<2;j++)
            if (!s->last[j] || io->now()-s->last[j]>=4000u) return LP_BUS;
        r.lo=mit_lo(i); r.hi=mit_hi(force[i]);
#ifdef YZ_LEG_LEAD_CUT
        if (s->cut&(1u<<i)) r.hi=mit_hi(reduced[i]);
#endif
        break;
    default: return LP_BUS;
    }
    unsigned addr,dlc;
    if (!lp_frame(&r,&addr,&dlc)) return LP_TRIP;
    const unsigned now=io->now();
    if (s->deadline && now>=s->deadline) return LP_TIME;
    volatile TrackEvent *e=&l->events[l->count++];
    *e=(TrackEvent){.submit=now,.id=r.id,.op=op,.lo=r.lo,.hi=r.hi};
    if (!io->send(&r,e) || !(now<e->tx && e->tx<e->rx && e->rx-now<1800)) return LP_BUS;
    if (s->deadline && e->rx>=s->deadline) return LP_TIME;
    if (op==TP_GET || op==TP_SET) {
        if (e->a!=r.lo || e->b!=value) return LP_SETUP;
        e->valid=1;
        return 0;
    }
    if ((e->a&255)!=(r.id+(enabled?16:0))) return LP_FEEDBACK;
    const unsigned mos=(e->b>>16)&255,rotor=e->b>>24;
    const unsigned v=(e->a>>24)*16+((e->b>>4)&15);
    const unsigned t=(e->b&15)*256+((e->b>>8)&255);
    const int pos=(int)(((e->a>>8)&255)*256+((e->a>>16)&255));
    const int delta=(pos-(int)stand[i])*(i?1:-1);
    s->travel[i]=delta;
    s->quiet[i]=v>=2038 && v<=2057 && t>=2041 && t<=2054;
    if (!mos || !rotor || mos>=40 || rotor>=40) return LP_TRIP;
    if (op==TP_DISABLE) { e->valid=1; return 0; }
    if (s->last[i] && (e->rx<=s->last[i] || e->rx-s->last[i]>4000)) return LP_BUS;
    s->last[i]=e->rx;
    if (!l->stop && !l->moves[0] && op!=TP_MOVE && (delta || !s->quiet[i])) return LP_TRIP;
    e->valid=1;
    if (!enabled) return 0;
    if (op==TP_MOVE) ++l->moves[i];
    if (v<1925 || v>2170 || t<1756 || t>2339) return LP_TRIP;
    if (delta>s->peak[i]) s->peak[i]=delta;
    if (delta<0 || s->peak[i]-delta>=2) return LP_REVERSE;
    int difference=s->travel[0]-s->travel[1];
    unsigned skew=(unsigned)(difference<0?-difference:difference);
    if (skew>l->peak_diff) l->peak_diff=skew;
    if (skew>=LP_DIFF) return LP_SKEW;
    if (delta>=LP_TRAVEL) return LP_FIRST_LIMIT;
#ifdef YZ_LEG_LEAD_CUT
    if (op==TP_POLL
#ifdef YZ_LEG_EARLY_CUT
        || op==TP_MOVE
#endif
    ) {
        s->forward[i]=i?(int)v:4095-(int)v;
        if (i) {
            const int dv=s->forward[0]-s->forward[1];
            const unsigned leader=lp_leader(difference,dv,s->last[1]-s->last[0]);
#ifdef YZ_LEG_EARLY_CUT
            if (op==TP_MOVE) {
                s->move_leader=leader;
                s->move_rx=e->rx;
                s->move_dv=dv;
                return 0;
            }
            /* A growing speed gap in two separate exchanges within one cycle.
             * A repeated sample or a partial round cannot advance the cut. */
            unsigned dt=e->rx-s->move_rx;
            if (leader && leader==s->move_leader && dt>=500 && dt<=1800 &&
                (leader==1 ? dv>s->move_dv : dv<s->move_dv)) s->cut|=leader;
            s->move_leader=0;
#endif
            /* Latch one reduction per axis until FD. */
            if (leader && leader==s->previous_leader) s->cut|=leader;
            s->previous_leader=leader;
        }
    }
#endif
    return 0;
}

static unsigned begin(Pair *s,bool powered)
{
    LegPairIO *io=s->io;
    volatile LegPairLog *l=io->log;
    for (unsigned i=0;i<2;i++)
        if (l->origin[i]!=stand[i] || !io->service() ||
            transact(s,i,TP_GET,0,false)) return LP_PREFLIGHT;
    for (unsigned k=0;k<16;k++) {
        unsigned start=io->now();
        for (unsigned i=0;i<2;i++)
            if (transact(s,i,TP_POLL,0,false)) return LP_PREFLIGHT;
        while (io->now()-start<LP_PERIOD) if (!io->service()) return LP_PREFLIGHT;
    }
    if (!powered) return LP_READY;
    for (unsigned i=0;i<2;i++) {
        l->changed|=1u<<i;
        if (transact(s,i,TP_SET,400,false) || transact(s,i,TP_GET,400,false)) return LP_SETUP;
    }
    s->last[0]=s->last[1]=0;
    for (unsigned i=0;i<2;i++)
        if (transact(s,i,TP_POLL,0,false) || transact(s,i,TP_ZERO,0,false)) return LP_SETUP;
    l->start=io->now();
    s->deadline=l->start+LP_DURATION;
    for (unsigned i=0;i<2;i++) {
        l->attempted|=1u<<i;
        if (transact(s,i,TP_ENABLE,0,true) || transact(s,i,TP_ZERO,0,true)) return LP_SETUP;
    }
    for (unsigned i=0;i<2;i++)
        if (transact(s,i,TP_POLL,0,true)) return LP_SETUP;
    unsigned first=io->now();
    for (unsigned k=0;k<LP_DURATION/LP_PERIOD;k++) {
        while (io->now()-first<k*LP_PERIOD) {
            if (io->now()>=s->deadline) return LP_TIME;
            if (!io->service()) return LP_BUS;
        }
        if (io->now()+LP_PERIOD>s->deadline) return LP_TIME;
        for (unsigned slot=0;slot<4;slot++) {
            unsigned rc=transact(s,slot%2,slot<2?TP_MOVE:TP_POLL,0,true);
            if (rc) return rc;
        }
        if (io->now()-first>=(k+1)*LP_PERIOD) return LP_BUS;
    }
    return LP_TIME;
}

static void stop(Pair *s)
{
    LegPairIO *io=s->io;
    volatile LegPairLog *l=io->log;
    s->deadline=0;
    l->stop=io->now();
    if (!l->changed) return;
    /* Neither a bad bus health reading nor one missing FD can veto the other FD. */
    for (unsigned k=0;k<3 && l->disabled!=l->attempted;k++)
        for (unsigned i=0;i<2;i++)
            if ((l->attempted & ~l->disabled & (1u<<i)) &&
                !transact(s,i,TP_DISABLE,0,false)) l->disabled|=1u<<i;
    if (l->disabled!=l->attempted) { l->cleanup_fault=1; return; }
    int low[2]={0}, high[2]={0};
    s->last[0]=s->last[1]=0;
    unsigned start=io->now(),at=start;
    while (l->still<16) {
        if (io->now()-start>=500000) { l->cleanup_fault=2; return; }
        while (io->now()-at<LP_PERIOD)
            if (!io->service()) { l->cleanup_fault=3; return; }
        at=io->now();
        bool quiet=true;
        for (unsigned i=0;i<2;i++) {
            if (transact(s,i,TP_POLL,0,false)) { l->cleanup_fault=4; return; }
            int p=s->travel[i];
            if (!l->still || p<low[i]) low[i]=p;
            if (!l->still || p>high[i]) high[i]=p;
            if (!s->quiet[i] || high[i]-low[i]>1) quiet=false;
        }
        l->still=quiet ? l->still+1 : 0;
    }
    for (unsigned i=0;i<2;i++)
        if ((l->changed&(1u<<i)) && !transact(s,i,TP_SET,0,false) &&
            !transact(s,i,TP_GET,0,false)) l->restored|=1u<<i;
    if (l->restored!=l->changed) l->cleanup_fault=5;
}

void lp_run(LegPairIO *io,const unsigned origin[2],bool powered)
{
    volatile LegPairLog *l=io->log;
    Pair s={.io=io};
    for (unsigned i=0;i<16;i++) ((volatile uint32_t *)l)[i]=0;
    for (unsigned i=0;i<2;i++) l->origin[i]=origin[i];
    l->reason=begin(&s,powered);
    stop(&s);
    l->magic=0x4c503738;
}
