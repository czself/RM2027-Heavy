#include "track_pair.h"
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) {fprintf(stderr,"%d: %s\n",__LINE__,#x);exit(1);} }while(0)

/* Fixed CAN replies exercise sequencing and fault injection. No mechanics. */
static TrackLog logbuf;
static unsigned clock_us,active,watch[2],moves[2],off[2],failed;
static unsigned peak_kp[2];
static const unsigned origin[2]={39392,34589};
enum { NORMAL, PARTIAL_ON, NO_REPLY, REVERSE, SKEW, OVER_SPEED, BAD_SOURCE,
       LOCKED, NO_FD, TIMEOUT, TOO_LATE, MISSING_ZERO, BAD_RESTORE, OUTAGE, STATIC_ERROR,
       TERMINAL_GAP, COASTING, LATE_POLL, RECOVER, CREEP, WRONG_SIGN, FAST, JUMP,
       NOISE, DOUBLE_NOISE, LATE_NOISE, BIG_NOISE, RIGHT_NOISE, MOVED, BEFORE_ON,
       SLOW_SETTLE, UNSETTLED, EDGE_LEFT, EDGE_RIGHT, TRACK_LAG };
static unsigned post_pairs;
static unsigned now(void){ return clock_us; }
static bool service(void){ clock_us+=5; return !(failed==OUTAGE && moves[0]); }

static bool transfer(const TrackRequest *r,volatile TrackEvent *e)
{
    unsigned addr,dlc;
    CHECK(tp_frame(r,&addr,&dlc));
    CHECK(r->id==5 || r->id==6);
    unsigned i=r->id-5, mask=1u<<i;
    CHECK(addr==(r->op<=TP_SET?0x7ff:r->id));
    CHECK(dlc==(r->op==TP_GET?4:8));
    CHECK(!r->deadline || now()<r->deadline);
    clock_us+=160;
    e->tx=now();
    clock_us+=180;
    e->rx=now();
    if (failed==LATE_POLL && moves[i]==2 && i==0 && r->op==TP_POLL) {
        clock_us+=1100;
        e->rx=now();
    }
    if (r->op==TP_GET || r->op==TP_SET) {
        CHECK(!active);
        if (r->op==TP_SET) {
            if (failed==BAD_RESTORE && i==1 && r->hi==0) return false;
            watch[i]=r->hi;
        }
        e->a=r->lo;e->b=watch[i];
        return true;
    }
    if (r->op==TP_ENABLE) {
        CHECK(!(active&mask) && watch[0]==400 && watch[1]==400);
        active|=mask;
        if (i && failed==PARTIAL_ON) return false;
    }
    if (r->op==TP_MOVE) {
        CHECK(active==3 && watch[0]==400 && watch[1]==400);
        unsigned target=((r->lo>>8)&255)+256*(r->lo&255);
        CHECK((i?target-origin[i]:origin[i]-target)==4*(moves[i]+1) || moves[i]>=24 || failed==TIMEOUT);
        unsigned kp=((r->lo>>24)&15)*256+(r->hi&255);
        CHECK(kp>=327 && kp<=2295 && (kp-327)%82==0 && (r->hi>>24)==255);
        CHECK(kp<=327+82*(moves[i]>23?(moves[i]-22+(failed==TRACK_LAG?3:0))/2:0));
        if (kp>peak_kp[i]) peak_kp[i]=kp;
        TrackRequest bad=*r;
        bad.hi^=1u<<8;
        CHECK(!tp_frame(&bad,&addr,&dlc));
        bad=*r;
        bad.hi^=1u;
        CHECK(!tp_frame(&bad,&addr,&dlc));
        moves[i]++;
        if (failed==NO_REPLY && i) return false;
        if (failed==TOO_LATE) {clock_us+=2100;e->rx=clock_us;}
    }
    if (r->op==TP_ZERO && failed==MISSING_ZERO && !i) return false;
    if (r->op==TP_DISABLE) {
        off[i]++;
        if (failed==NO_FD && !i) return false;
        active&=~mask;
    }
    int delta=moves[i]>24 ? 96 : (int)(4*moves[i]);
    if ((failed==EDGE_LEFT || failed==EDGE_RIGHT) && moves[i]>=24) {
        delta=88;
        if (i==failed-EDGE_LEFT && moves[i]<32 && moves[i]%2) delta=87;
    }
    if (failed==TRACK_LAG && moves[i]>=24)
        delta=moves[i]>=32 ? 92 : 72+(int)(moves[i]-24)+ (i?6:0);
    if (failed==STATIC_ERROR && delta>52) delta=52;
    if ((failed==TERMINAL_GAP || failed==COASTING || failed==RECOVER) && moves[i]>=24)
        delta=(failed==RECOVER && moves[i]>=32) ? 92 : (i ? 53 : 71);
    if (failed>=CREEP && failed<=JUMP && moves[i]>=24) {
        delta=52+(int)(moves[i]-24)*(failed==JUMP?2:1);
        if (delta>=92) delta=92;
    }
    if (failed==TIMEOUT) delta=0;
    if (moves[i] && failed==REVERSE && !i) delta=-2;
    if (moves[i] && failed==SKEW && !i) delta=42;
    unsigned p=i ? origin[i]+delta : origin[i]-delta;
    unsigned v=2048;
    if (failed==COASTING && moves[i]>=24 && active) v=2051;
    if (failed>=CREEP && failed<=JUMP && moves[i]>=24 && delta<92 && active) {
        v=failed==FAST ? 2055 : 2053;
        if ((!i)!=(failed==WRONG_SIGN)) v=4095-v;
    }
    if ((failed==OVER_SPEED && moves[i]) || failed==LOCKED) v=2200;
    unsigned n=logbuf.count;
    if (failed>=NOISE && failed<BEFORE_ON && n==13 && failed!=RIGHT_NOISE && failed!=LATE_NOISE)
        v=failed==BIG_NOISE ? 2043 : 2044;
    if (!i && r->op==TP_POLL && logbuf.disabled==3) {
        CHECK(!active);
        post_pairs++;
        if ((failed==SLOW_SETTLE && post_pairs<=58) || failed==UNSETTLED) v=2044;
    }
    if ((failed==DOUBLE_NOISE && n==15) || (failed==RIGHT_NOISE && n==14) ||
        (failed==LATE_NOISE && n==35) || (failed==BEFORE_ON && n==71)) v=2051;
    if (failed==MOVED && n==15) p++;
    e->a=r->id|((active&mask)?16:0)|((p>>8)<<8)|((p&255)<<16)|((v>>4)<<24);
    e->b=0x14140008u|((v&15)<<4);
    if (failed==BAD_SOURCE && moves[i] && r->op==TP_MOVE) e->a^=3;
    return true;
}

static bool run(unsigned fault,bool powered)
{
    failed=fault;
    active=clock_us=post_pairs=0;
    for (unsigned i=0;i<2;i++) peak_kp[i]=moves[i]=off[i]=watch[i]=0;
    TrackIO io={now,service,transfer,&logbuf};
    bool ok=tp_run(&io,origin,powered);
    CHECK(logbuf.magic==0x54503536 && logbuf.count<TP_CAP);
    if (logbuf.attempted) CHECK(off[0] && off[1]);
    if (fault!=NO_FD) CHECK(!active);
    if (ok && powered) CHECK(logbuf.goal_count==16 && logbuf.still==16 &&
        logbuf.disabled==3 && logbuf.neutral==3 && !watch[0] && !watch[1]);
    return ok;
}
int main(void)
{
    for (unsigned slow=0;slow<2;slow++) {
        unsigned goals[2]={84,84};
        int sample[2]={61,61};
        sample[slow]=42;
        for (unsigned n=0;n<3;n++) CHECK(tp_advance(goals,sample));
        CHECK(goals[slow]==96 && goals[1-slow]==84);
        sample[slow]=29;
        CHECK(!tp_advance(goals,sample));
        CHECK(goals[slow]==96 && goals[1-slow]==84);
        sample[slow]=60;
        CHECK(tp_advance(goals,sample) && goals[1-slow]==88);
        goals[slow]=76;
        goals[1-slow]=44;
        sample[slow]=42;
        for (unsigned k=0;k<7;k++) CHECK(tp_advance(goals,sample));
        CHECK(goals[slow]==96 && goals[1-slow]==64);
    }
    unsigned a,b;
    CHECK(!tp_frame(&(TrackRequest){.id=7,.op=TP_DISABLE,.lo=UINT32_MAX,.hi=0xfdffffff},&a,&b));
    CHECK(!tp_frame(&(TrackRequest){.id=6,.op=TP_SET,.lo=0x09550006,.hi=1},&a,&b));
    CHECK(run(NORMAL,false) && logbuf.count==66 && !logbuf.attempted && !logbuf.changed);
    CHECK(run(NOISE,false) && logbuf.count==66 && !logbuf.attempted);
    CHECK(run(NOISE,true));
    for (unsigned fault=DOUBLE_NOISE;fault<=BEFORE_ON;fault++) {
        CHECK(!run(fault,true) && !logbuf.attempted && logbuf.reason==TP_PREFLIGHT);
        CHECK(!watch[0] && !watch[1]);
    }
    CHECK(run(NORMAL,true));
    unsigned active_us=logbuf.stopped-logbuf.started;
    for (unsigned i=0;i<2;i++) {
        CHECK(run(EDGE_LEFT+i,true));
        CHECK(peak_kp[i]==491 && peak_kp[1-i]==327);
    }
    CHECK(run(TRACK_LAG,true) && peak_kp[0]>peak_kp[1]);
    CHECK(peak_kp[1]==327+4*82);
    CHECK(run(SLOW_SETTLE,true) && post_pairs==74 && logbuf.restored==3);
    CHECK(logbuf.stopped-logbuf.started==active_us);
    CHECK(!run(UNSETTLED,true) && post_pairs==96 && !logbuf.restored &&
          watch[0]==400 && watch[1]==400 && logbuf.disabled==3);
    CHECK(run(RECOVER,true) && peak_kp[0]==327 && peak_kp[1]==491);
    CHECK(run(CREEP,true) && peak_kp[0]>327 && peak_kp[1]>327);
    for (unsigned i=WRONG_SIGN;i<=JUMP;i++)
        CHECK(run(i,true) && peak_kp[0]==327 && peak_kp[1]==327);
    for (unsigned i=PARTIAL_ON;i<=LATE_POLL;i++) {
        CHECK(!run(i,true));
        if (i==LOCKED) CHECK(!logbuf.changed && !logbuf.attempted);
        if (i==SKEW) CHECK(logbuf.reason==TP_SKEW);
        if (i==NO_FD) CHECK(off[0]==3 && off[1]==1 && !logbuf.restored);
        if (i==PARTIAL_ON) CHECK(!moves[0] && !moves[1]);
        if (i==MISSING_ZERO) CHECK(logbuf.neutral==2);
        if (i==STATIC_ERROR) CHECK(logbuf.reason==TP_NO_PROGRESS && logbuf.restored==3 &&
                                   logbuf.still==16 && logbuf.stopped-logbuf.started<200000);
        if (i==TERMINAL_GAP) CHECK(logbuf.reason==TP_NO_PROGRESS && peak_kp[0]==327 &&
                                  peak_kp[1]==491 && logbuf.restored==3);
        if (i==COASTING) CHECK(peak_kp[0]==327 && peak_kp[1]==327);
        if (i==LATE_POLL) CHECK(logbuf.reason==TP_BUS && moves[0]==2 && logbuf.restored==3);
    }
    return 0;
}
