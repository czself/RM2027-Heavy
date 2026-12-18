#include "track_pair.h"
#include "preflight.h"
#if defined(YZ_DM_TRACK_BENCH) == defined(YZ_DM_LEG_BENCH) || defined(YZ_DM_CAPTURE) || defined(YZ_DM_STOP_PROBE)
#error "Bench image must be isolated"
#endif
#ifdef YZ_DM_LEG_BENCH
#include "leg_pair.h"
_Static_assert(YZ_DM_LEG_BENCH==0 || YZ_DM_LEG_BENCH==1,"bench selection");
#else
_Static_assert(YZ_DM_TRACK_BENCH==0 || YZ_DM_TRACK_BENCH==1,"bench selection");
#endif

static uint32_t epoch;
static void (*drain)(void);
static uint32_t now(void) { return (DWT->CYCCNT-epoch)/84u; }
static bool service(void)
{
    drain();
    if (!clean(epoch) || (CAN1->RF1R&CAN_RF1R_FOVR1)) return false;
    for (unsigned i=0;i<4;i++) if (report.joint.wheel[i].peak>12) return false;
    return true;
}

static bool transfer(const TrackRequest *r,volatile TrackEvent *e)
{
    unsigned addr,dlc;
#ifdef YZ_DM_LEG_BENCH
    if (!lp_frame(r,&addr,&dlc)) return false;
#else
    if (!tp_frame(r,&addr,&dlc)) return false;
#endif
#if !YZ_DM_TRACK_BENCH && !YZ_DM_LEG_BENCH
    if ((r->op!=TP_POLL && r->op!=TP_GET) || addr!=0x7ff || r->hi) return false;
#endif
    const bool off=r->op==TP_DISABLE;
    CAN_TypeDef *c=CAN1;
    if (off) {
        if (!(c->TSR&CAN_TSR_TME0)) {
            c->TSR=CAN_TSR_ABRQ0;
            while (!(c->TSR&CAN_TSR_TME0)) {
                drain();
                if (now()-e->submit>=1200) return false;
            }
        }
        for (unsigned i=0;i<3 && (c->RF0R&CAN_RF0R_FMP0);i++) c->RF0R=CAN_RF0R_RFOM0;
    }
    CAN_TxMailBox_TypeDef *m=&c->sTxMailBox[0];
    for (unsigned retry=0;;retry++) {
        if (!(c->MCR&CAN_MCR_NART) || !(c->TSR&CAN_TSR_TME0) ||
            (c->RF0R&CAN_RF0R_FMP0) || (!off && !service()) || now()-e->submit>=1200) return false;
        c->TSR=CAN_TSR_RQCP0;
        m->TIR=addr<<21;
        m->TDTR=dlc;
        m->TDLR=r->lo;
        m->TDHR=r->hi;
        __DMB();
        if (m->TIR!=(addr<<21) || (m->TDTR&15)!=dlc || m->TDLR!=r->lo || m->TDHR!=r->hi ||
            (r->deadline && now()>=r->deadline)) return false;
        m->TIR=(addr<<21)|CAN_TI0R_TXRQ;
        while (!(c->TSR&CAN_TSR_RQCP0)) {
            drain();
            if (now()-e->submit>=1200 || (!off && !service()) ||
                (r->deadline && now()>=r->deadline)) {
                c->TSR=CAN_TSR_ABRQ0;
                return false;
            }
        }
        unsigned flags=c->TSR&15;
        if (flags==3) break;
        if (flags!=5 || retry>=6 || (!off && r->op!=TP_POLL && r->op!=TP_GET &&
                                    r->op!=TP_SET)) return false;
        unsigned at=now();
        while (now()-at<61+17*retry) drain();
    }
    e->tx=now();
    if (c->RF0R&CAN_RF0R_FMP0) return false;
    while (!(c->RF0R&CAN_RF0R_FMP0)) {
        drain();
        if (now()-e->submit>=1800 || (!off && !service()) ||
            (r->deadline && now()>=r->deadline)) return false;
    }
    CAN_FIFOMailBox_TypeDef *rx=&c->sFIFOMailBox[0];
    e->rx=now();
    e->a=rx->RDLR;
    e->b=rx->RDHR;
    bool ok=!(c->RF0R&CAN_RF0R_FOVR0) && !rx->RIR && (rx->RDTR&15)==8;
    c->RF0R=CAN_RF0R_RFOM0;
    return ok && (off || service());
}

#ifdef YZ_DM_LEG_BENCH
void dm_leg_bench(void (*poll)(void),uint32_t wheel_epoch)
#else
void dm_track_bench(void (*poll)(void),uint32_t wheel_epoch)
#endif
{
    epoch=wheel_epoch;
    drain=poll;
#ifdef YZ_DM_LEG_BENCH
    volatile LegPairLog *l=(void*)0x20006000;
    LegPairIO io={now,service,transfer,l};
#else
    volatile TrackLog *l=(void*)0x20006000;
    TrackIO io={now,service,transfer,l};
#endif
    for (unsigned i=0;i<sizeof(*l)/4;i++) {
        ((volatile uint32_t *)l)[i]=0;
        if (!(i&7)) drain();
    }
    unsigned origin[2]={0};
    bool ok=inventory(epoch) && service();
    for (unsigned i=0;i<4 && ok;i++) {
        if (report.timeout_raw[i]) ok=false;
        for (unsigned n=0;n<DM_ROUNDS;n++) {
            const volatile DmPose *p=&report.poses[n][i];
            unsigned mos=(p->hi>>16)&255,rotor=p->hi>>24;
            unsigned tq=(p->hi&15)*256+((p->hi>>8)&255),tol=i<2?20:7;
            if (!mos || !rotor || mos>=40 || rotor>=40 ||
                tq<2048-tol || tq>2047+tol) ok=false;
            drain();
        }
    }
#ifdef YZ_DM_LEG_BENCH
    if (ok) for (unsigned i=0;i<2;i++) origin[i]=code(report.poses[DM_ROUNDS-1][i+2].lo);
    lp_run(&io,origin,YZ_DM_LEG_BENCH!=0);
#else
    if (ok) for (unsigned i=0;i<2;i++) origin[i]=code(report.poses[DM_ROUNDS-1][i].lo);
    tp_run(&io,origin,YZ_DM_TRACK_BENCH!=0);
#endif
}
