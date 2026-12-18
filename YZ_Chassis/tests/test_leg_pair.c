/* Transaction fixtures only, no motor model and no device access. */
#include "leg_pair.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(c) do { if (!(c)) {fprintf(stderr,"line %d: %s\n",__LINE__,#c);exit(1);} } while (0)
static LegPairLog logbuf;
static uint32_t clock_us;
static unsigned fail_at,wrong_at,fd_count[2],on,timeout[2],moves[2],fault;
#ifdef YZ_LEG_UP_32
#if defined(YZ_LEG_EARLY_CUT)
static const unsigned origin[]={35257,28785};
#elif defined(YZ_LEG_LEAD_CUT)
static const unsigned origin[]={35257,28782};
#elif defined(YZ_LEG_TRIM_LEFT)
static const unsigned origin[]={35257,28761};
#else
static const unsigned origin[]={35257,28759};
#endif
enum { DEADLINE=54000, END_MOVE=16 };
#else
static const unsigned origin[]={35257,28754};
enum { DEADLINE=27000, END_MOVE=8 };
#endif
static unsigned count;
static uint32_t now(void){return clock_us;}
static bool service(void){clock_us+=5; return true;}
static bool send(const TrackRequest *r,volatile TrackEvent *e)
{
    unsigned a,n,i=r->id-7;
    CHECK(i<2 && lp_frame(r,&a,&n));
    CHECK(a==(r->op<=TP_SET?0x7ff:r->id) && n==(r->op==TP_GET?4:8));
    CHECK(++count==logbuf.count);
    if (logbuf.stop) CHECK(r->op<=TP_SET || r->op==TP_DISABLE);
    if (r->op==TP_DISABLE) {
        ++fd_count[i];
        on&=~(1u<<i);
        if (fault==1 && !i) return false;
    }
    if (r->op==TP_SET) {
        if (r->hi==0) CHECK(!on && logbuf.still==16 && timeout[i]==400);
        else CHECK(r->hi==400 && !on);
        timeout[i]=r->hi;
    }
    if (r->op==TP_ENABLE) {
        CHECK(timeout[0]==400 && timeout[1]==400 && !(on&(1u<<i)));
        on|=1u<<i;
    }
    if (r->op==TP_MOVE) {
        CHECK(on==3 && r->deadline==logbuf.start+DEADLINE && clock_us<r->deadline);
#ifdef YZ_LEG_TRIM_LEFT
#ifdef YZ_LEG_SOFT_LEFT
        const unsigned left_base=0x50070000u;
        const unsigned left_cut=0x60070000u;
        TrackRequest old=*r;
        old.hi=0x40070000u;
        CHECK(!lp_frame(&old,&a,&n));
#else
        const unsigned left_base=0x40070000u;
#ifdef YZ_LEG_LEAD_CUT
        const unsigned left_cut=0x50070000u;
#endif
#endif
#ifdef YZ_LEG_LEAD_CUT
        if ((fault==8+i && moves[i]>=2) || (fault==11+i && moves[i]>=1)) {
            CHECK(r->hi==(i?0xca080000u:left_cut));
        } else
#endif
        CHECK(r->hi==(i?0xda080000u:left_base));
        TrackRequest prior=*r;
        prior.hi=i?0xdb080000u:0x25070000u;
        CHECK(!lp_frame(&prior,&a,&n));
#else
        CHECK(r->hi==(i?0xda080000u:0x25070000u));
#endif
        ++moves[i];
    }
    e->tx=clock_us+=155;
    e->rx=clock_us+=120;
    if (count==fail_at) return false;
    if (r->op==TP_GET || r->op==TP_SET) {
        e->a=r->lo;
        e->b=timeout[i];
    } else {
        int step=0;
        if (moves[i]) {
            static const int codes[]={0,0,1,1,2,3,5,7,8,11,14,17,20,23,26,29,32,32,32};
            step=codes[moves[i]];
            if (fault==2 && !i) step=-1;
            if (fault==3 && i) step=0;
            if (fault==4) step=0;
            if (fault==5 && !on) step=(int)(count/2%2)*3;
            if (fault==6 && i && moves[i]==END_MOVE-1) step=LP_TRAVEL;
        }
        unsigned p=origin[i]+(i?step:-step);
        e->a=r->id+((on&(1u<<i))?16:0)+((p>>8)<<8)+((p&255)<<16)+0x7f000000u;
        e->b=0x151400f8u;
#ifdef YZ_LEG_LEAD_CUT
#ifdef YZ_LEG_EARLY_CUT
        if ((r->op==TP_POLL || r->op==TP_MOVE) && on==3 && moves[i]==1 &&
            (fault==11+i || (!i && fault==13))) {
            unsigned magnitude=r->op==TP_MOVE || fault==13 ? 10 : 13;
            unsigned speed=i?2047+magnitude:2048-magnitude;
            e->a=(e->a&0xffffffu)|((speed>>4)<<24);
            e->b=(e->b&~0xf0u)|((speed&15)<<4);
        }
#endif
        if (r->op==TP_POLL && on==3 && moves[i] && moves[i]<=2 &&
            (fault==8+i || (fault==10 && moves[i]==1 && i==1))) {
            unsigned speed=i?2064:2031;
            e->a=(e->a&0xffffffu)|((speed>>4)<<24);
            e->b=(e->b&~0xf0u)|((speed&15)<<4);
        }
#endif
        if (fault==7 && moves[i]) e->b=0x1514ffffu;
    }
    if (count==wrong_at) e->a^=1;
    return true;
}
static void run(bool powered,unsigned err,unsigned fail,unsigned wrong,int offset)
{
    clock_us=1000000; count=on=0; fault=err; fail_at=fail; wrong_at=wrong;
    memset(&logbuf,0xa5,sizeof logbuf);
    for (unsigned i=0;i<2;i++) moves[i]=timeout[i]=fd_count[i]=0;
    LegPairIO io={now,service,send,&logbuf};
    unsigned positions[]={origin[0]+offset,origin[1]};
    lp_run(&io,positions,powered);
    CHECK(logbuf.magic==0x4c503738 && count<LP_CAP);
    for (unsigned i=0;i<2;i++) if (logbuf.attempted&(1u<<i)) CHECK(fd_count[i]);
    CHECK(!on);
    if (logbuf.start) CHECK(logbuf.stop-logbuf.start<=DEADLINE);
}
int main(void)
{
    run(false,0,0,0,0);
    CHECK(logbuf.reason==LP_READY && !logbuf.changed && count==34);
    run(true,0,0,0,1);
    CHECK(logbuf.reason==LP_PREFLIGHT && count==0);
    run(true,0,0,0,0);
    CHECK(logbuf.reason==LP_FIRST_LIMIT && logbuf.moves[0]==END_MOVE && logbuf.moves[1]==END_MOVE-1);
    CHECK(logbuf.disabled==3 && logbuf.still==16 && logbuf.restored==3 && !logbuf.cleanup_fault);
    unsigned total=count;
    for (unsigned j=1;j<=total;j++) {
        run(true,0,j,0,0);
        CHECK(logbuf.reason!=LP_FIRST_LIMIT || logbuf.cleanup_fault || fd_count[0]+fd_count[1]>2);
        run(true,0,0,j,0);
        CHECK(logbuf.reason!=LP_FIRST_LIMIT || logbuf.cleanup_fault || fd_count[0]+fd_count[1]>2);
    }
    run(true,1,0,0,0);
    CHECK(fd_count[0]==3 && fd_count[1]==1 && !logbuf.restored && logbuf.cleanup_fault);
    run(true,2,0,0,0);
    CHECK(logbuf.reason==LP_REVERSE && moves[1]==0);
    run(true,3,0,0,0);
    CHECK(logbuf.reason==LP_SKEW);
    run(true,4,0,0,0);
    CHECK(logbuf.reason==LP_TIME);
    run(true,5,0,0,0);
    CHECK(logbuf.cleanup_fault && !logbuf.restored && logbuf.still<16);
    run(true,6,0,0,0);
    CHECK(logbuf.reason==LP_FIRST_LIMIT && moves[0]==END_MOVE-1 && moves[1]==END_MOVE-1);
    run(true,7,0,0,0);
    CHECK(logbuf.reason==LP_TRIP);
#ifdef YZ_LEG_LEAD_CUT
    CHECK(lp_leader(0,9,850)==1 && lp_leader(0,-9,850)==2);
    CHECK(!lp_leader(1,-9,850) && !lp_leader(2,8,200) && !lp_leader(-2,-9,851));
    CHECK(!lp_leader(-4,-10,500) && !lp_leader(0,15,0));
    for (unsigned i=8;i<=10;i++) {
        run(true,i,0,0,0);
        CHECK(logbuf.reason==LP_FIRST_LIMIT && logbuf.restored==3);
    }
#ifdef YZ_LEG_EARLY_CUT
    for (unsigned i=11;i<=13;i++) {
        run(true,i,0,0,0);
        CHECK(logbuf.reason==LP_FIRST_LIMIT && logbuf.restored==3);
    }
#endif
#endif
    printf("%u transfer failures and wrong sources, stop and direction checks passed\n",total*2);
}
