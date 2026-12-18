/* 失能验证专用。独立 SRAM 镜像的发送白名单为状态查询和指定轴 FD。
 * TXOK 后先接收直接应答，另起查询才允许更新静止记录。 */
#include "stm32f407xx.h"
#include "preflight.h"
#include "trial.h"

#if !defined(YZ_DM_STOP_PROBE) || !defined(DM_POSE) || defined(DM_ALLOW_ID) || DM_SCAN_BUS != 1
#error "Only the CAN1 stop probe can link this file"
#endif
_Static_assert(YZ_DM_STOP_PROBE >= 5 && YZ_DM_STOP_PROBE <= 8, "DM ID");
enum { ID=YZ_DM_STOP_PROBE, INDEX=ID-5, N=16, MHZ=84 };
#ifdef YZ_DM_PAIR_STOP
_Static_assert(ID==7, "pair stop is restricted to 7 and 8");
enum { AXES=2 };
#else
enum { AXES=1 };
#endif
typedef struct { uint32_t submit_us, tx_us, rx_us, lo, hi; } Sample;
typedef struct {
    uint32_t id, phase, count, disabled, still, faults;
    Sample event[1+N];
} StopLog;
static volatile StopLog *const logbuf=(void*)0x20006000;
_Static_assert(sizeof(StopLog)==364, "StopLog format");
static uint32_t epoch, wheel_epoch;
static uint32_t us(void) { return (DWT->CYCCNT-epoch)/MHZ; }

/* 一次只有一个请求。只对明确丢失仲裁的查询重排，失能帧不重发。 */
static bool request(unsigned id,volatile Sample *out,bool query,void (*service)(void))
{
    if (id<ID || id>=ID+AXES) return false;
    out->submit_us=us();
    for (unsigned n=0;;++n) {
        if (!clean(wheel_epoch) || (CAN1->RF0R & CAN_RF0R_FMP0) || !(CAN1->TSR&CAN_TSR_TME0))
            return false;
        CAN1->TSR=CAN_TSR_RQCP0;
        CAN1->sTxMailBox[0].TDTR=8;
        CAN1->sTxMailBox[0].TDLR=query ? (0x00cc0000u|id) : 0xffffffffu;
        CAN1->sTxMailBox[0].TDHR=query ? 0 : 0xfdffffffu;
        CAN1->sTxMailBox[0].TIR=((query ? 0x7ffu : id)<<21)|CAN_TI0R_TXRQ;
        while (!(CAN1->TSR&CAN_TSR_RQCP0)) {
            service();
            if (us()-out->submit_us>=1800) { CAN1->TSR=CAN_TSR_ABRQ0; return false; }
        }
        uint32_t flags=CAN1->TSR&15;
        if (flags==3) break;
        if (!query || flags!=5 || n>=8 || us()-out->submit_us>=1800) return false;
        const uint32_t start=us();
        while(us()-start<61+17*n) service();
    }
    out->tx_us=us();
    if (CAN1->RF0R & CAN_RF0R_FMP0) return false;
    while (!(CAN1->RF0R&CAN_RF0R_FMP0)) {
        service();
        if (us()-out->submit_us>=2500) return false;
    }
    out->rx_us=us();
    CAN_FIFOMailBox_TypeDef *m=&CAN1->sFIFOMailBox[0];
    const bool valid=m->RIR==0 && (m->RDTR&15)==8;
    out->lo=m->RDLR; out->hi=m->RDHR;
    CAN1->RF0R=CAN_RF0R_RFOM0;
    return valid && clean(wheel_epoch) && out->rx_us>out->tx_us && out->rx_us-out->submit_us<2500 &&
           disabled(id-5,out->lo,out->hi) && same_position(id-5,out->lo,false);
}

void dm_stop_probe(void (*service)(void), uint32_t start)
{
    wheel_epoch=start;
    for (unsigned i=0;i<AXES*sizeof *logbuf/4;i++) ((volatile uint32_t*)logbuf)[i]=0;
    for (unsigned a=0;a<AXES;a++) logbuf[a].id=ID+a;
    if (!inventory(wheel_epoch)) return;
    if (AXES==2) for (unsigned i=0;i<4;i++) if (report.timeout_raw[i]) return;
    for (unsigned a=0;a<AXES;a++) logbuf[a].phase=1;
    for (unsigned n=1;n<=4;n++) {
        DmReply r;
        const unsigned i=(INDEX+n)%4;
        const uint32_t before=report.rx[0];
        if (!clean(wheel_epoch) || (CAN1->RF0R & CAN_RF0R_FMP0) ||
            !exchange(1,0x00cc0005u+i,0,&r) || r.src || r.len!=8 || report.rx[0]!=before+1 ||
            !disabled(i,r.lo,r.hi) || !same_position(i,r.lo,false)) return;
    }
    DmTrial state[AXES]={0};
    epoch=DWT->CYCCNT;
    /* 已失能的静态联检。两次直接回复均不计入后续 16 轮。 */
    for (unsigned a=0;a<AXES;a++) {
        volatile StopLog *log=&logbuf[a];
        const YzFrame fd={.bus=1,.id=ID+a,.dlc=8,.data={255,255,255,255,255,255,255,253}};
        state[a].limits.id=ID+a;
        state[a].stage=DM_TRIAL_STOPPING;
        log->phase=2;
        if (!request(ID+a,&log->event[0],false,service) ||
            !dm_trial_stop_sent(&state[a],&fd,log->event[0].tx_us/1000)) return;
        log->phase=3;
    }
    DmTrialInput in={0};
    for (unsigned k=1;k<=N;k++) {
        while (us()<3000*k) service();
        for (unsigned a=0;a<AXES;a++) {
            volatile StopLog *log=&logbuf[a];
            volatile Sample *p=&log->event[k];
            DmTrial *t=&state[a];
            if (!request(ID+a,p,true,service) || p->submit_us/1000<=t->stop_ms ||
                (k>1 && p->rx_us-log->event[k-1].rx_us>4000) ||
                p->submit_us<=log->event[k-1].rx_us) return;
            in.now=us()/1000; in.bus_ok=clean(wheel_epoch);
            in.motor_id[INDEX+a]=p->lo&15;
            in.motor[INDEX+a]=(YzSample){.valid=true,.stamp_ms=p->rx_us/1000,
                .dm_status=(p->lo>>4)&15,.position_rad=25.f*code(p->lo)/65535.f-12.5f,
                .speed=(ID+a<7?30.f:10.f)*(2.f*speed(p->lo,p->hi)/4095.f-1)};
            bool complete=dm_trial_check_stop(t,&in);
            log->count=k;
            log->disabled=t->disabled_confirmed;
            log->still=t->still_confirmed;
            if (!t->disabled_confirmed || complete!=(k==N)) return;
        }
    }
    const bool fault=!clean(wheel_epoch);
    for (unsigned a=0;a<AXES;a++) {
        logbuf[a].faults=fault;
        if (!fault) logbuf[a].phase=4;
    }
}
