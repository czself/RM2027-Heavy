#include "yz_track_keys.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do {if (!(x)) {fprintf(stderr,"%d: %s\n",__LINE__,#x);exit(1);}} while (0)
enum { NONE, BAD_PREFLIGHT, BAD_SOURCE, PARTIAL_ENABLE, MISSING_MOVE,
       MISSING_ZERO, MISSING_FD, BAD_RESTORE, LATE_MOVE, STUCK, SPEED, OUTAGE,
       STUCK_LEFT, STUCK_RIGHT };
typedef struct {
    uint32_t now, active, watch[2], positions[2];
    unsigned moves[2], zeros[2], disables[2], enables[2], polls[2], gets[2];
    unsigned preflight[2], total, mode, bad_trigger, speed[2], sent[2];
    bool service_ok;
} Mock;
static Mock mock;
static YzTrackKeys keys;
static YzRadio radio;

static uint32_t now(void *user) {return ((Mock *)user)->now;}
static bool service(void *user)
{
    Mock *m=user;
    return m->service_ok && !(m->mode==OUTAGE && m->moves[0]);
}
static bool transfer(void *user,const YzTrackKeyRequest *r,YzTrackKeyReply *reply)
{
    Mock *m=user;
    unsigned addr,dlc;
    CHECK(yz_track_keys_frame(r,&addr,&dlc));
    CHECK(r->id==5 || r->id==6);
    CHECK((int32_t)(r->deadline_us-m->now)>0);
    unsigned i=r->id-5,bit=1u<<i;
    m->total++;
    m->now+=100;reply->tx_us=m->now;
    m->now+=120;reply->rx_us=m->now;
    if (r->op==YTK_GET || r->op==YTK_SET) {
        CHECK(addr==0x7ff && dlc==(r->op==YTK_GET ? 4 : 8));
        CHECK(!m->active);
        if (r->op==YTK_GET) m->gets[i]++;
        if (r->op==YTK_SET) {
            if (m->mode==BAD_RESTORE && !r->hi && i) return false;
            CHECK(r->hi==0 || r->hi==400);
            m->watch[i]=r->hi;
        }
        reply->lo=r->lo;reply->hi=m->watch[i];return true;
    }
    CHECK(addr==(r->op==YTK_POLL ? 0x7ffu : r->id) && dlc==8);
    if (r->op==YTK_ENABLE) {
        CHECK(!m->active || m->active==1);
        CHECK(m->preflight[0]>=32 && m->preflight[1]>=32);
        CHECK(m->watch[0]==400 && m->watch[1]==400);
        m->enables[i]++;m->active|=bit;
        if (m->mode==PARTIAL_ENABLE && !i) return false;
    } else if (r->op==YTK_DISABLE) {
        m->disables[i]++;
        if (m->mode==MISSING_FD && !i) return false;
        m->active&=~bit;
    } else if (r->op==YTK_PREPARE) {
        CHECK(!(m->active&bit));
    } else if (r->op==YTK_ZERO) {
        CHECK(m->active&bit);
        m->zeros[i]++;
        if (m->mode==MISSING_ZERO && !i) return false;
    } else if (r->op==YTK_MOVE || r->op==YTK_CRUISE) {
        CHECK(m->active==3);
        bool cruise=radio.forward==.6f && !radio.left && !radio.yaw;
        CHECK((r->op==YTK_CRUISE)==cruise);
        CHECK((((r->lo>>24)&15)*256+(r->hi&255))==(cruise ? 450 : 327));
        CHECK((((r->hi>>8)&255)*16+((r->hi>>20)&15))==491);
        YzTrackKeyRequest corrupt=*r;
        corrupt.op=cruise ? YTK_MOVE : YTK_CRUISE;
        CHECK(!yz_track_keys_frame(&corrupt,&addr,&dlc));
        m->moves[i]++;
        unsigned target=((r->lo&255)<<8)|((r->lo>>8)&255);
        m->sent[i]=target;
        CHECK(abs((int)target-(int)m->positions[i])<=72);
        if (m->mode!=STUCK && m->mode!=STUCK_LEFT+i) m->positions[i]=target;
        if (m->mode==MISSING_MOVE && !i) return false;
        if (m->mode==LATE_MOVE && !i) {
            m->now+=1800;reply->rx_us=m->now;
        }
    } else if (r->op==YTK_POLL) {
        m->polls[i]++;
        if (!m->active) m->preflight[i]++;
    } else CHECK(false);
    unsigned status=(m->active&bit) ? 1 : 0;
    unsigned v=(m->mode==BAD_PREFLIGHT && !m->active && !i) ? 2044 : 2047;
    if (status && m->speed[i]) v=m->speed[i];
    if (m->mode==SPEED && m->moves[0] && status) v=2116;
    unsigned p=m->positions[i],t=2047;
    reply->lo=r->id|(status<<4)|((p>>8)<<8)|((p&255)<<16)|((v>>4)<<24);
    reply->hi=(v&15)<<4 | (t>>8) | (t&255)<<8 | 20u<<16 | 20u<<24;
    if (m->mode==BAD_SOURCE && m->moves[0] && status && !m->bad_trigger++) reply->lo^=1;
    return true;
}

static void setup(unsigned mode)
{
    mock=(Mock){.now=1000,.positions={39000,35000},.service_ok=true,.mode=mode};
    radio=(YzRadio){.valid=true,.keyboard=true,.mode=YZ_MIDDLE};
    const YzTrackKeyIo io={.user=&mock,.now_us=now,.service=service,.exchange=transfer};
    CHECK(yz_track_keys_init(&keys,&io));
    CHECK(keys.stage==YTK_WAIT);
}
static void tick(void)
{
    mock.now+=1000;radio.stamp_ms=mock.now/1000;radio.good++;
    yz_track_keys_tick(&keys,&radio,radio.stamp_ms);
}
static void until(unsigned stage,unsigned maximum)
{
    while (maximum-- && keys.stage!=stage) tick();
    CHECK((unsigned)keys.stage==stage);
}
static void arm(void)
{
    tick();
    radio.enabled=true;
    until(YTK_READY,200);
    CHECK(!mock.active && !keys.changed && !keys.attempted);
}
static void run(float forward,float left,float yaw)
{
    radio.proceed=true;radio.forward=forward;radio.left=left;radio.yaw=yaw;
    until(YTK_RUNNING,50);
    for (unsigned n=0;n<40 && keys.stage==YTK_RUNNING;n++) tick();
}
static void release(void)
{
    radio.proceed=false;radio.forward=radio.left=radio.yaw=0;
}
static void next_move(void)
{
    unsigned before=mock.moves[1];
    for (unsigned n=0;n<8 && mock.moves[1]==before;n++) tick();
    CHECK(keys.stage==YTK_RUNNING && mock.moves[1]==before+1);
}
static void stopped(unsigned state)
{
    until(state,700);
    CHECK(!mock.active && mock.watch[0]==0 && mock.watch[1]==0);
    CHECK(keys.disabled==3 && keys.still==16 && keys.restored==3);
}

int main(void)
{
    setup(NONE);
    radio.enabled=true;
    for (unsigned i=0;i<150;i++) tick();
    CHECK(keys.stage==YTK_WAIT && !mock.total);
    radio.enabled=false;arm();run(.6f,0,0);
    CHECK(keys.stage==YTK_RUNNING && mock.positions[0]<39000 && mock.positions[1]>35000);
    CHECK(mock.enables[0]==1 && mock.enables[1]==1);
    release();stopped(YTK_STOPPED);
    CHECK(mock.zeros[0]==1 && mock.zeros[1]==1);
    CHECK((yz_track_keys_status(&keys)&255)==YTK_STOPPED);
    until(YTK_READY,200);run(-.6f,0,0);
    CHECK(keys.stage==YTK_RUNNING && keys.position[0]>keys.origin[0] && keys.position[1]<keys.origin[1]);
    release();stopped(YTK_STOPPED);

    setup(NONE);arm();run(.6f,0,0);
    unsigned began=mock.now, start_pos=mock.positions[1];
    while (mock.now-began<10000000u) tick();
    CHECK(keys.stage==YTK_RUNNING);
    float measured=(mock.positions[1]-start_pos)*(25.f/65535.f)*1000000.f/(mock.now-began);
    CHECK(fabsf(measured-.45f)<.002f);
    radio.forward=.3f;next_move();
    radio.forward=1.f;next_move();
    radio.forward=.6f;radio.yaw=.6f;next_move();
    radio.yaw=0;radio.forward=0;next_move();
    release();stopped(YTK_STOPPED);

    /* Equal speed in the two opposite encoder conventions. Exercise the
     * limiter, then replay the actual left overspeed fault (raw 1978). */
    setup(STUCK);arm();run(.6f,0,0);
    for (unsigned speed=2081;speed<=2115;speed++) {
        mock.speed[0]=4095-speed;
        mock.speed[1]=speed;
        next_move();
        for (unsigned i=0;i<2;i++) {
            int sign=i ? 1 : -1;
            int lead=sign*((int)(keys.target[i]+.5f)-(int)keys.position[i]);
            int wire=sign*((int)mock.sent[i]-(int)keys.position[i]);
            CHECK(wire>=0 && wire<=lead);
            CHECK(speed==2081 ? wire==lead : wire<lead);
        }
    }
    CHECK(keys.cruise_trim[0]==51 && keys.cruise_trim[1]==51);
    mock.speed[0]=2045;mock.speed[1]=2078;
    for (unsigned n=0;n<13;++n) {
        next_move();
        unsigned trim=n<12 ? 47-4*n : 0;
        CHECK(keys.cruise_trim[0]==trim && keys.cruise_trim[1]==trim);
        CHECK(mock.sent[0]==(unsigned)(keys.target[0]+.5f)+trim);
        CHECK(mock.sent[1]+trim==(unsigned)(keys.target[1]+.5f));
    }
    mock.speed[0]=1989;
    next_move();
    CHECK(keys.cruise_trim[0]>0 && !keys.cruise_trim[1]);
    mock.speed[0]=1974;
    unsigned sent=mock.moves[0];
    until(YTK_CLOSING,10);
    CHECK(keys.reason==YTK_SPEED && mock.moves[0]==sent);
    stopped(YTK_FAULT);

    setup(STUCK);arm();run(.6f,0,0);
    mock.speed[0]=1989;
    next_move();
    CHECK(keys.cruise_trim[0]>0);
    mock.speed[0]=2047;
    radio.forward=-.3f;
    next_move();
    CHECK(!keys.cruise_trim[0] && !keys.cruise_trim[1]);
    mock.speed[0]=1978;
    until(YTK_CLOSING,10);
    CHECK(keys.reason==YTK_SPEED);
    stopped(YTK_FAULT);

    for (unsigned direction=0;direction<2;direction++) {
        setup(NONE);arm();run(0,direction ? 0 : .6f,direction ? -.6f : 0);
        CHECK(keys.stage==YTK_RUNNING);
        CHECK(direction ? mock.positions[0]<39000 && mock.positions[1]<35000 :
                          mock.positions[0]>39000 && mock.positions[1]>35000);
        release();stopped(YTK_STOPPED);
    }
    setup(BAD_PREFLIGHT);tick();radio.enabled=true;until(YTK_FAULT,700);
    CHECK(!keys.attempted && !keys.changed && !mock.active);
    /* Interrupted previous session left only the known temporary watchdog.
     * Recover while disabled, with no enable and no movement frames. */
    setup(NONE);mock.watch[0]=mock.watch[1]=400;
    tick();radio.enabled=true;until(YTK_STOPPED,900);
    CHECK(!mock.active && !mock.enables[0] && !mock.enables[1]);
    CHECK(!mock.moves[0] && !mock.moves[1] && mock.watch[0]==0 && mock.watch[1]==0);
    setup(NONE);tick();radio.enabled=true;radio.proceed=true;radio.forward=.6f;
    for (unsigned i=0;i<30;i++) tick();
    CHECK(!mock.active && !keys.attempted);

    const unsigned faults[]={BAD_SOURCE,PARTIAL_ENABLE,MISSING_MOVE,LATE_MOVE,SPEED,OUTAGE};
    for (unsigned n=0;n<sizeof faults/sizeof *faults;n++) {
        setup(faults[n]);arm();radio.proceed=true;radio.forward=.6f;
        until(YTK_FAULT,700);
        CHECK(!mock.active && mock.watch[0]==0 && mock.watch[1]==0);
        unsigned count=mock.enables[0];
        for (unsigned i=0;i<50;i++) tick();
        CHECK(keys.stage==YTK_FAULT && mock.enables[0]==count);
    }
    setup(MISSING_ZERO);arm();run(.6f,0,0);release();stopped(YTK_FAULT);
    CHECK(keys.retained_target && mock.disables[0] && mock.disables[1]);
    radio.enabled=false;
    for (unsigned i=0;i<30;i++) tick();
    radio.enabled=true;
    for (unsigned i=0;i<30;i++) tick();
    CHECK(keys.stage==YTK_FAULT && mock.enables[0]==1);

    setup(MISSING_FD);arm();run(.6f,0,0);release();until(YTK_FAULT,100);
    CHECK(mock.disables[0]==3 && mock.disables[1]==1 && mock.watch[0]==400);
    setup(BAD_RESTORE);arm();run(.6f,0,0);release();until(YTK_FAULT,200);
    CHECK(!mock.active && mock.watch[0]==0 && mock.watch[1]==400);
    setup(STUCK);arm();radio.proceed=true;radio.forward=.6f;until(YTK_FAULT,700);
    CHECK(keys.reason==YTK_STALLED && !mock.active && !mock.watch[0] && !mock.watch[1]);

    for (unsigned side=0;side<2;side++) {
        /* During a turn the two travel distances are intentionally different.
         * The individual stall detector must still name the correct axis. */
        setup(STUCK_LEFT+side);arm();radio.proceed=true;radio.left=.6f;
        until(YTK_CLOSING,500);
        CHECK(keys.reason==YTK_STALLED && keys.stalled_id==5+side);
        CHECK(keys.position[side]==keys.origin[side]);
        CHECK(keys.position[1-side]!=keys.origin[1-side]);
        stopped(YTK_FAULT);
        CHECK(keys.stalled_id==5+side && !keys.cleanup_reason);
        release();radio.enabled=false;tick();arm();
        CHECK(!keys.stalled_id);
    }

    for (unsigned side=0;side<2;side++) for (int dir=-1;dir<=1;dir+=2) {
        setup(STUCK);arm();run(.6f*dir,0,0);
        int along=dir*(side ? 1 : -1);
        for (unsigned i=0;i<2;i++)
            keys.target[i]=keys.origin[i]+(i ? dir : -dir)*72;
        mock.positions[side]=keys.origin[side]+16*along;
        next_move();
        CHECK((keys.target[side]-keys.position[side])*along==48);
        CHECK((keys.position[1-side]-keys.target[1-side])*along==72);
        mock.positions[side]=keys.origin[side]+31*along;
        next_move();
        CHECK((keys.target[side]-keys.position[side])*along==3);
        unsigned before=mock.moves[0]+mock.moves[1];
        mock.positions[side]=keys.origin[side]+32*along;
        until(YTK_CLOSING,10);
        CHECK(keys.reason==YTK_SKEW && !keys.stalled_id);
        CHECK(before==mock.moves[0]+mock.moves[1]);
        stopped(YTK_FAULT);
        CHECK(keys.neutral==3 && !keys.cleanup_reason);
    }
    setup(STUCK);arm();run(.6f,0,0);
    mock.positions[1]+=20;
    next_move();
    radio.forward=-.6f;
    next_move();
    CHECK(keys.straight.direction==-1 && keys.straight.start[1]==mock.positions[1]);
    radio.forward=0;
    next_move();
    CHECK(!keys.straight.direction);
    mock.positions[1]+=33;
    radio.forward=.6f;
    next_move();
    CHECK(keys.straight.direction==1 && keys.straight.start[1]==mock.positions[1]);
    release();stopped(YTK_STOPPED);

    /* Space can precede W by more than the stall interval. A motor with no
     * target change should still get the same response window after W. */
    setup(STUCK);arm();radio.proceed=true;until(YTK_RUNNING,50);
    unsigned idle=mock.now;
    while (mock.now-idle<447000u) tick();
    CHECK(keys.stage==YTK_RUNNING && mock.positions[0]==39000 && mock.positions[1]==35000);
    unsigned pressed=mock.now;
    radio.forward=.6f;
    until(YTK_CLOSING,500);
    CHECK(keys.reason==YTK_STALLED && mock.now-pressed>=240000u && mock.now-pressed<=256000u);
    stopped(YTK_FAULT);

    /* 2834 capture: enabled at 26520, idle polls settled at 26519
     * for over 400 ms before the first W. Mirror the one-code change. */
    for (unsigned side=0;side<2;side++) {
        setup(STUCK);mock.positions[0]=26520;mock.positions[1]=47186;
        arm();radio.proceed=true;until(YTK_RUNNING,50);
        mock.positions[side]=side ? 47187 : 26519;
        idle=mock.now;
        while (mock.now-idle<429000u) tick();
        CHECK(keys.stage==YTK_RUNNING);
        pressed=mock.now;radio.forward=.6f;
        until(YTK_CLOSING,500);
        CHECK(keys.reason==YTK_STALLED && mock.now-pressed>=240000u && mock.now-pressed<=256000u);
        stopped(YTK_FAULT);
    }
    /* A two-code displacement during the hold remains outside the exception. */
    setup(STUCK);arm();radio.proceed=true;until(YTK_RUNNING,50);
    mock.positions[0]-=2;
    idle=mock.now;
    while (mock.now-idle<420000u) tick();
    pressed=mock.now;radio.forward=.6f;
    until(YTK_CLOSING,15);
    CHECK(keys.reason==YTK_STALLED && keys.stalled_id==5 && mock.now-pressed<20000u);
    stopped(YTK_FAULT);

    /* An actual demand followed by a one-code residual must not qualify. */
    setup(STUCK);arm();run(.6f,0,0);
    radio.forward=0;
    mock.positions[0]=(unsigned)(keys.target[0]+.5f)+1;
    mock.positions[1]=(unsigned)(keys.target[1]+.5f);
    idle=mock.now;
    while (mock.now-idle<420000u) tick();
    CHECK(keys.stage==YTK_RUNNING && keys.straight.demanded[0]);
    pressed=mock.now;radio.forward=.6f;
    until(YTK_CLOSING,15);
    CHECK(keys.reason==YTK_STALLED && keys.stalled_id==5 && mock.now-pressed<20000u);
    stopped(YTK_FAULT);

    /* A neutral interval with unresolved tracking error must not restart
     * the timeout. The next demand must encounter the existing fault. */
    setup(STUCK);arm();run(.6f,0,0);
    radio.forward=0;
    idle=mock.now;
    while (mock.now-idle<300000u) tick();
    radio.forward=.6f;
    pressed=mock.now;
    until(YTK_CLOSING,10);
    CHECK(keys.reason==YTK_STALLED && mock.now-pressed<7000u);
    stopped(YTK_FAULT);

    setup(NONE);arm();run(.6f,0,0);
    radio.valid=false;tick();until(YTK_FAULT,700);
    CHECK(!mock.active && mock.disables[0] && mock.disables[1]);
    setup(NONE);arm();run(.6f,0,0);
    mock.now+=10000;tick();until(YTK_FAULT,700);CHECK(keys.reason==YTK_TIMING && !mock.active);
    setup(NONE);arm();run(.6f,0,0);
    radio.forward=NAN;tick();until(YTK_FAULT,700);CHECK(keys.reason==YTK_INPUT && !mock.active);

    YzTrackKeyRequest req={.id=7,.op=YTK_DISABLE,.lo=UINT32_MAX,.hi=0xfdffffffu};
    unsigned can_id,dlc;
    CHECK(!yz_track_keys_frame(&req,&can_id,&dlc));
    req.id=5;req.op=YTK_SET;req.lo=0x09550005;req.hi=1;
    CHECK(!yz_track_keys_frame(&req,&can_id,&dlc));
    puts("track keyboard sequencing, polarity, input loss and cleanup tests passed");
    return 0;
}
