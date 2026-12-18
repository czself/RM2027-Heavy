/* 单轴专用工程。发布的无动力观察镜像不保留此发送器。 */
#include "axis.h"
#include "preflight.h"
#include <string.h>

enum { ID=YZ_DM_CAPTURE, INDEX=ID-5, PERIOD_US=3000, CAPACITY=1024 };
_Static_assert(ID>=5 && ID<=8 && (YZ_DM_DIRECTION==1 || YZ_DM_DIRECTION==-1), "axis");
typedef struct {
    uint32_t submit_us, tx_us, rx_us, id, lo, hi, rx_lo, rx_hi, stage;
} Event;
typedef struct {
    uint32_t id, fault, count, stage, lost, breaks, disabled, still;
    uint32_t magic, end, rid9, enabled_at_ms, off_at_ms;
    int32_t direction;
    Event events[CAPACITY];
} AxisLog;
_Static_assert(sizeof(AxisLog)==36920,"axis log ABI");
static volatile AxisLog *const logbuf=(void*)0x2000b000;
typedef struct {
    void (*drain)(void);
    uint32_t start, base, last_byte, size, deadline, sequence;
    uint8_t packet[ET08_FRAME_BYTES];
    DmTrialInput in;
    DmTrial state;
} Session;

static uint32_t us(const Session *s) { return (DWT->CYCCNT-s->start)/84u; }

static void radio_start(void)
{
    RCC->AHB1ENR|=RCC_AHB1ENR_GPIOCEN;
    RCC->APB1ENR|=RCC_APB1ENR_USART3EN;
    (void)RCC->APB1ENR;
    GPIOC->AFR[1]=(GPIOC->AFR[1]&~(15u<<12))|(7u<<12);
    GPIOC->MODER=(GPIOC->MODER&~(3u<<22))|(2u<<22);
    USART3->CR1=0;
    USART3->CR2=0x2000;
    USART3->CR3=0;
    USART3->BRR=420;
    (void)USART3->SR;
    (void)USART3->DR;
    USART3->CR1=USART_CR1_UE|USART_CR1_M|USART_CR1_PCE|USART_CR1_RE;
}

/* 等待仲裁、应答和周期间隙时持续收四轮和 SBUS。 */
static void service(Session *s)
{
    s->drain();
    const uint32_t now=us(s);
    YzRadio *r=&s->in.rc;
    const unsigned sr=USART3->SR;
    if (sr&(USART_SR_RXNE|15u)) {
        const uint8_t data=USART3->DR;
        if (sr&15u || s->size>=sizeof s->packet || (s->size && now-s->last_byte>500)) {
            s->size=0;
            yz_radio_offline(r);
            return;
        }
        s->packet[s->size++]=data;
        s->last_byte=now;
    }
    if (s->size && now-s->last_byte>500) {
        uint32_t lost=r->lost;
        yz_radio_feed(r,s->packet,s->size,now/1000);
        if (r->lost!=lost) yz_radio_offline(r);
        s->size=0;
    }
}

static bool permit(Session *s)
{
    const YzRadio *r=&s->in.rc;
    const DmTrial *t=&s->state;
    const uint32_t now=us(s)/1000;
    for (unsigned i=0;i<4;i++)
        if (!s->in.motor[i].valid || now-s->in.motor[i].stamp_ms>4) return false;
    return clean(s->base) && us(s)<s->deadline && r->valid && r->enabled &&
        r->proceed && !r->sd_transition && r->height==YZ_DOWN && r->sb_position==YZ_DOWN &&
        r->pauses==t->pauses && r->stick_events==t->sticks && r->breaks==t->breaks &&
        r->lost==t->lost && now-r->stamp_ms<YZ_RADIO_TIMEOUT_MS &&
        now-t->start<t->limits.duration_ms && now-s->in.now<=1;
}

typedef enum { POLL, ENABLE, MOVE, STOP } Operation;

/* 单个邮箱、单份所有权。使能和运动帧不重放，停机路径独立于遥控许可。 */
static bool transfer(Session *s, Operation op, unsigned id, const YzFrame *cmd)
{
    if (id<5 || id>8 || !(CAN1->TSR&CAN_TSR_TME0)) return false;
    const bool drive=op==ENABLE || op==MOVE;
    const unsigned addr=op==POLL ? 0x7ff : ID;
    uint32_t lo=0x00cc0000u|id, hi=0;
    if (op!=POLL) {
        if (id!=ID || !cmd || cmd->bus!=1 || cmd->id!=ID || cmd->dlc!=8) return false;
        memcpy(&lo,cmd->data,4);
        memcpy(&hi,cmd->data+4,4);
        if (op==STOP && (lo!=0xffffffffu || hi!=0xfdffffffu)) return false;
        if (op==ENABLE && (lo!=0xffffffffu || hi!=0xfcffffffu)) return false;
        if (op==MOVE && lo==0xffffffffu && (hi&0xffffffu)==0xffffffu) return false;
    }
    volatile Event *e=&logbuf->events[s->sequence++%CAPACITY];
    *e=(Event){.submit_us=us(s),.id=addr,.lo=lo,.hi=hi,.stage=s->state.stage};
    logbuf->count=s->sequence;
    CAN_TxMailBox_TypeDef *m=&CAN1->sTxMailBox[0];
    for (unsigned retry=0;;retry++) {
        service(s);
        if (op!=STOP && (!clean(s->base) || (CAN1->RF0R&CAN_RF0R_FMP0))) return false;
        if (!(CAN1->TSR&CAN_TSR_TME0) || us(s)-e->submit_us>=1200) return false;
        CAN1->TSR=CAN_TSR_RQCP0;
        m->TIR=addr<<21;
        m->TDTR=8;
        m->TDLR=lo;
        m->TDHR=hi;
        __DMB();
        if (m->TIR!=(addr<<21) || m->TDLR!=lo || m->TDHR!=hi ||
            (m->TDTR&15)!=8 || (drive && !permit(s))) return false;
        m->TIR=(addr<<21)|CAN_TI0R_TXRQ;
        while (!(CAN1->TSR&CAN_TSR_RQCP0)) {
            service(s);
            if (us(s)-e->submit_us>=1200 || (drive && !permit(s))) {
                CAN1->TSR=CAN_TSR_ABRQ0;
                return false;
            }
        }
        const unsigned flags=CAN1->TSR&15;
        if (flags==3) break;
        if (op!=POLL || flags!=5 || retry>=4) return false;
    }
    e->tx_us=us(s);
    if (op==ENABLE && !dm_trial_enable_sent(&s->state,cmd,e->tx_us/1000)) return false;
    if (op==STOP && !dm_trial_stop_sent(&s->state,cmd,e->tx_us/1000)) return false;
    if (CAN1->RF0R&CAN_RF0R_FMP0) return false;
    while (!(CAN1->RF0R&CAN_RF0R_FMP0)) {
        service(s);
        if (us(s)-e->submit_us>=1800 || (drive && !permit(s))) return false;
    }
    CAN_FIFOMailBox_TypeDef *rx=&CAN1->sFIFOMailBox[0];
    e->rx_us=us(s);
    const bool valid=!rx->RIR && (rx->RDTR&15)==8;
    e->rx_lo=rx->RDLR;
    e->rx_hi=rx->RDHR;
    CAN1->RF0R=CAN_RF0R_RFOM0;
    if (!valid || !clean(s->base) || (e->rx_lo&15)!=id || e->rx_us<=e->tx_us ||
        e->rx_us-e->submit_us>=1800) return false;
    const unsigned mos=(e->rx_hi>>16)&255, rotor=e->rx_hi>>24;
    const uint8_t threshold=s->state.limits.temp_limit;
    if (drive && (!mos || !rotor || mos>=threshold || rotor>=threshold)) return false;
    if (op!=POLL) return (e->rx_lo&255)==(id+(drive?16:0));
    if (id==ID && s->state.stage==DM_TRIAL_STARTING &&
        (!s->state.enable_sent || e->submit_us/1000<=s->state.enable_ms)) return false;
    const unsigned i=id-5;
    s->in.motor_id[i]=e->rx_lo&15;
    s->in.motor[i]=(YzSample){.valid=true,.stamp_ms=e->rx_us/1000,
        .mos_temp=mos,.rotor_temp=rotor,
        .dm_status=(e->rx_lo>>4)&15,.position_rad=25.f*code(e->rx_lo)/65535.f-12.5f,
        .speed=(i<2?30.f:10.f)*(2.f*speed(e->rx_lo,e->rx_hi)/4095.f-1),
        .torque_nm=(i<2?10.f:28.f)*(2.f*(((e->rx_hi&15)<<8)|((e->rx_hi>>8)&255))/4095.f-1)};
    return true;
}

static void shutdown_axis(Session *s)
{
    const YzFrame fd={.bus=1,.dlc=8,.id=ID,.data={255,255,255,255,255,255,255,253}};
    s->state.stage=DM_TRIAL_STOPPING;
    const uint32_t start=us(s);
    uint32_t next_fd=start;
    uint32_t previous_rx=0;
    /* 实测上收后可能要超过 150 ms 才静止。只延长独立查询观察期，
     * 不延长运动、首次失能或失能重试时限。 */
    while (us(s)-start<500000) {
        service(s);
        if (!s->state.stop_sent || !s->state.disabled_confirmed) {
            if (us(s)-start>=150000) break;
            if (us(s)<next_fd) continue;
            next_fd=us(s)+PERIOD_US;
            if (!transfer(s,STOP,ID,&fd)) continue;
        }
        const uint32_t next=us(s)+2000;
        while (us(s)<next) service(s);
        if (!transfer(s,POLL,ID,NULL)) {
            s->state.disabled_confirmed=false;
            s->state.still_samples=0;
            continue;
        }
        const uint32_t rx=logbuf->events[(s->sequence-1)%CAPACITY].rx_us;
        if (rx-start>=500000) break;
        if (previous_rx && rx-previous_rx>4000) s->state.still_samples=0;
        previous_rx=rx;
        s->in.now=us(s)/1000;
        s->in.bus_ok=clean(s->base);
        if (dm_trial_check_stop(&s->state,&s->in)) {
            s->state.stage=DM_TRIAL_DONE;
            break;
        }
    }
    logbuf->disabled=s->state.disabled_confirmed;
    logbuf->still=s->state.still_confirmed;
    if (!s->state.still_confirmed) logbuf->fault|=16;
}

void dm_axis_run(const AxisSetup *cfg, void (*drain)(void), uint32_t wheel_epoch)
{
    logbuf->magic=0;
    logbuf->id=ID;
    logbuf->direction=YZ_DM_DIRECTION;
    logbuf->rid9=report.timeout_raw[INDEX];
    logbuf->end=logbuf->lost=logbuf->breaks=logbuf->enabled_at_ms=logbuf->off_at_ms=0;
    logbuf->stage=DM_TRIAL_LOCKED;
    logbuf->fault=1;
    logbuf->count=logbuf->disabled=logbuf->still=0;
    if (!cfg || !cfg->cutoff_checked || !cfg->watchdog_checked || !cfg->supported ||
        !cfg->clearance_checked || cfg->limits.id!=ID || cfg->limits.direction!=YZ_DM_DIRECTION ||
        !cfg->limits.timeout_raw || cfg->limits.timeout_raw!=report.timeout_raw[INDEX] ||
        cfg->earliest_ms<=2*PERIOD_US/1000 || cfg->earliest_ms>cfg->latest_ms ||
        cfg->latest_ms>cfg->safe_exit_ms || cfg->safe_exit_ms>=YZ_RADIO_TIMEOUT_MS ||
        !clean(wheel_epoch)) {
        __DMB();
        logbuf->magic=0x595a4131;
        return;
    }
    Session s={.drain=drain,.base=wheel_epoch,.start=DWT->CYCCNT};
    s.in.independent_stop_ok=cfg->cutoff_checked;
    s.in.timeout_verified=cfg->watchdog_checked;
    s.in.timeout_raw=report.timeout_raw[INDEX];
    radio_start();
    logbuf->fault=0;
    for (unsigned n=0;n<3000;n++) {
        s.deadline=(n+1)*PERIOD_US;
        while (us(&s)<n*PERIOD_US) service(&s);
        /* 所选轴最后轮询，隔开直接应答和下一轮独立刷新。 */
        for (unsigned k=1;k<=4;k++) {
            if (!transfer(&s,POLL,5+(INDEX+k)%4,NULL)) { logbuf->fault=2; goto end; }
        }
        service(&s);
        s.in.now=us(&s)/1000;
        s.in.bus_ok=s.in.wheels_still=clean(wheel_epoch);
        if (!s.in.bus_ok || us(&s)>=s.deadline) { logbuf->fault=4; break; }
        if (s.state.stage==DM_TRIAL_LOCKED) {
            if (!s.in.rc.valid) continue;
            if (!dm_trial_begin(&s.state,&cfg->limits,&s.in)) { logbuf->fault=1; break; }
            continue;
        }
        YzFrame f;
        bool send=dm_trial_tick(&s.state,&s.in,&f);
        if (s.state.stage==DM_TRIAL_STOPPING || s.state.stage==DM_TRIAL_DONE) break;
        if (send && !transfer(&s,s.state.stage==DM_TRIAL_STARTING ? ENABLE : MOVE,ID,&f)) {
            logbuf->fault=8;
            break;
        }
    }
end:
    if (s.state.stage==DM_TRIAL_STARTING || s.state.stage==DM_TRIAL_MOVING ||
        s.state.stage==DM_TRIAL_STOPPING) shutdown_axis(&s);
    else logbuf->fault|=32;
    logbuf->stage=s.state.stage;
    logbuf->lost=s.in.rc.lost;
    logbuf->breaks=s.in.rc.breaks;
    logbuf->end=s.state.end ? s.state.end : DM_END_BUS;
    logbuf->enabled_at_ms=s.state.enable_ms;
    logbuf->off_at_ms=s.state.stop_ms;
    USART3->CR1=0;
    __DMB();
    logbuf->magic=0x595a4131;
}
