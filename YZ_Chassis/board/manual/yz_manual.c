#include "can.h"
#include "usart.h"
#include "board/yz_clock.h"
#include "board/drive/yz_io.h"
#include "board/drive/yz_settings.h"
#include "motion/yz_track_keys.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "yz_runtime.h"
#include <string.h>

/* Independent manual image. The production step calibration remains separate. */
#if !YZ_DAP_KEYBOARD || !YZ_STANDALONE_WHEELS || !YZ_MANUAL_KEYS
#error "Manual keyboard image configuration"
#endif
typedef struct { uint32_t magic, input, status, detail, position; } ManualMailbox;
volatile ManualMailbox yz_manual_mailbox;
volatile struct {
    uint32_t requests, queued_replies, arbitrations, stale_before_tx;
    uint32_t tx_timeouts, rx_timeouts, bad_frames, last_id, last_op, last_flags;
} yz_manual_transport;
static YzMotion wheels;
static YzFeedback feedback;
static YzDevices devices;
static YzTrackKeys tracks;
/* Cleanup polls overwrite position, speed, torque and last_change_us.
 * Preserve the first failed exchange or stall before the next tick. */
_Static_assert(sizeof(YzTrackKeys)==252,"manual track snapshot ABI");
volatile struct {
    uint32_t count,ms,input;
    YzTrackKeys before_cleanup;
} yz_manual_track_fault;
static volatile uint32_t errors;
static uint32_t last_cycle, selected, last_word, last_cycles, elapsed_us, remainder;
static uint16_t observed[4];
static uint32_t observed_ms[4];
static bool initialized, registered;
static StaticTask_t control_tcb;
static StackType_t control_stack[2048];
static QueueHandle_t rx_queue;
static StaticQueue_t rx_control;
static uint8_t rx_storage[36*sizeof(YzRxFrame)];

/* Read-only SWD diagnostics. Keep the four wheel samples that led to a
 * controller abort even after the next off frame clears the fault. */
typedef struct {
    uint32_t ms,input;
    uint8_t stage,reason,state,angle_id,stalled_id,trip,active,missing;
    int16_t rpm[4],request[4],feedback_current[4],command[4];
    uint32_t counts[4],age_ms[4];
} WheelSample;
_Static_assert(sizeof(WheelSample)==80,"manual wheel sample ABI");
enum { WHEEL_HISTORY=384 };
volatile struct {
    uint32_t count,fault_count;
    WheelSample last_fault;
    WheelSample history[WHEEL_HISTORY];
} yz_manual_wheel_log;

static void wheel_sample(uint32_t now)
{
    const YzChassis *c=&wheels.core;
    WheelSample s={.ms=now,.input=last_word,.stage=wheels.stage,.reason=wheels.reason,
        .state=c->state,.angle_id=c->angle_fault_id,.stalled_id=c->stalled_id,
        .trip=feedback.wheel_trip,.active=c->out.active,.missing=wheels.missing_wheels};
    for (unsigned i=0;i<WHEEL_COUNT;++i) {
        s.rpm[i]=(int16_t)feedback.wheel[i].speed;
        s.request[i]=(int16_t)c->out.rotor_rpm[i];
        s.feedback_current[i]=feedback.wheel_current[i];
        s.command[i]=c->out.current[i];
        s.counts[i]=feedback.encoder[i].counts;
        s.age_ms[i]=feedback.wheel[i].valid ? now-feedback.wheel[i].stamp_ms : UINT32_MAX;
    }
    uint32_t n=yz_manual_wheel_log.count;
    yz_manual_wheel_log.history[n%WHEEL_HISTORY]=s;
    if (s.stage==YZ_FAULT && s.reason!=YZ_LINK && (last_word & 2048u) &&
        (!n || yz_manual_wheel_log.history[(n-1)%WHEEL_HISTORY].stage!=YZ_FAULT)) {
        yz_manual_wheel_log.last_fault=s;
        ++yz_manual_wheel_log.fault_count;
    }
    __DMB();
    yz_manual_wheel_log.count=n+1;
}

static uint32_t microseconds(void *unused)
{
    (void)unused;
    const uint32_t now = DWT->CYCCNT;
    const uint32_t delta = now - last_cycles;
    last_cycles = now;
    const uint32_t whole = delta / 168, rem = remainder + delta % 168;
    elapsed_us += whole + rem / 168;
    remainder = rem % 168;
    return elapsed_us;
}

void yz_rx_from_isr(const YzRxFrame *item)
{
    if (xQueueSendFromISR(rx_queue,item,NULL)!=pdPASS) ++errors;
}
void yz_rx_error_from_isr(void) { ++errors; }
void CAN1_RX1_IRQHandler(void) { HAL_CAN_IRQHandler(&hcan1); }
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *can)
{
    if (can!=&hcan1) return;
    for (unsigned n=0;n<3 && HAL_CAN_GetRxFifoFillLevel(can,CAN_RX_FIFO1);n++) {
        CAN_RxHeaderTypeDef h;
        YzRxFrame f={.received_ms=HAL_GetTick(),.frame={.bus=1,.dlc=8}};
        if (HAL_CAN_GetRxMessage(can,CAN_RX_FIFO1,&h,f.frame.data)!=HAL_OK) { ++errors; return; }
        if (h.IDE!=CAN_ID_STD || h.RTR!=CAN_RTR_DATA || h.DLC!=8 || h.StdId<0x201 || h.StdId>0x204) { ++errors; continue; }
        f.frame.id=h.StdId;
        yz_rx_from_isr(&f);
    }
}

static bool service(void *unused)
{
    (void)unused;
    CAN_TypeDef *c = CAN1;
    YzRxFrame f;
    for (unsigned n=0;n<36 && xQueueReceive(rx_queue,&f,0)==pdPASS;n++) {
        if (yz_receive(&wheels.core,&feedback,&f.frame,f.received_ms)) yz_io_feedback(&f.frame);
    }
    microseconds(NULL);
    return !errors && !(c->ESR & (CAN_ESR_BOFF | CAN_ESR_EPVF)) && (c->MCR & CAN_MCR_NART);
}

/* Single outstanding request. An answer is accepted only after TXOK. */
static bool exchange(void *unused, const YzTrackKeyRequest *q, YzTrackKeyReply *reply)
{
    (void)unused;
    unsigned addr,dlc;
    const bool observe=q->id>=7 && q->id<=8 && q->op==1 &&
        q->lo==(0xcc0000u|q->id) && !q->hi;
    const unsigned rid=q->lo>>24;
    const bool readonly=q->id>=5 && q->id<=6 && q->op==2 && !q->hi &&
        q->lo==((rid<<24)|0x330000u|q->id) &&
        (rid==7 || rid==8 || rid==10 || rid==21 || rid==22 || rid==23);
    if (observe || readonly) { addr=0x7ff; dlc=observe?8:4; }
    else if (!yz_track_keys_frame(q,&addr,&dlc)) return false;
    const bool off=q->op==7;
    CAN_TypeDef *c=CAN1;
    const uint32_t begin=microseconds(NULL);
    ++yz_manual_transport.requests;
    yz_manual_transport.last_id=q->id;
    yz_manual_transport.last_op=q->op;
    if (!(c->TSR & CAN_TSR_TME0)) return false;
    if (c->RF0R & CAN_RF0R_FMP0) {
        if (!off) { ++yz_manual_transport.stale_before_tx; return false; }
        for (unsigned n=0;n<3 && (c->RF0R & CAN_RF0R_FMP0);n++) c->RF0R=CAN_RF0R_RFOM0;
    }
    if (!off && !service(NULL)) return false;
    CAN_TxMailBox_TypeDef *m=&c->sTxMailBox[0];
    for (unsigned retry=0;;retry++) {
        if (!(c->TSR & CAN_TSR_TME0) || (!off && !service(NULL)) ||
            (q->deadline_us && (int32_t)(microseconds(NULL)-q->deadline_us)>=0)) return false;
        c->TSR=CAN_TSR_RQCP0;
        m->TIR=addr<<21; m->TDTR=dlc; m->TDLR=q->lo; m->TDHR=q->hi;
        __DMB();
        if (m->TDLR!=q->lo || m->TDHR!=q->hi || (m->TDTR&15)!=dlc) return false;
        m->TIR=(addr<<21)|CAN_TI0R_TXRQ;
        while (!(c->TSR & CAN_TSR_RQCP0)) {
            const bool clean=service(NULL);
            if ((!off && !clean) || microseconds(NULL)-begin>=1200 ||
                (q->deadline_us && (int32_t)(microseconds(NULL)-q->deadline_us)>=0)) {
                c->TSR=CAN_TSR_ABRQ0;
                ++yz_manual_transport.tx_timeouts;
                return false;
            }
        }
        const uint32_t flags=c->TSR&15;
        yz_manual_transport.last_flags=flags;
        if (flags==3) break;
        if (flags==5) ++yz_manual_transport.arbitrations;
        /* RQCP|ALST with no TXOK proves nothing was transmitted. */
        if (flags!=5 || retry>=6 ||
            microseconds(NULL)-begin>=1000) return false;
        const uint32_t wait=microseconds(NULL);
        while (microseconds(NULL)-wait<61+17*retry) service(NULL);
    }
    reply->tx_us=microseconds(NULL);
    /* FIFO was empty before TXRQ. A response already present after TXOK is
     * legitimate, including when the wheel IRQ delayed software observation. */
    if (c->RF0R & CAN_RF0R_FMP0) ++yz_manual_transport.queued_replies;
    while (!(c->RF0R & CAN_RF0R_FMP0)) {
        const bool clean=service(NULL);
        if ((!off && !clean) || microseconds(NULL)-begin>=1800) {
            ++yz_manual_transport.rx_timeouts; return false;
        }
    }
    const CAN_FIFOMailBox_TypeDef *r=&c->sFIFOMailBox[0];
    reply->lo=r->RDLR; reply->hi=r->RDHR;
    const bool ok=!r->RIR && (r->RDTR&15)==8 &&
        (c->RF0R&CAN_RF0R_FMP0)==1 && !(c->RF0R&CAN_RF0R_FOVR0);
    if (!ok) ++yz_manual_transport.bad_frames;
    c->RF0R=CAN_RF0R_RFOM0;
    while (microseconds(NULL)==reply->tx_us) __NOP();
    reply->rx_us=microseconds(NULL);
    if (ok && q->op!=2 && q->op!=3 && (reply->lo&15)==q->id) {
        observed[q->id-5]=((reply->lo>>8)&255)*256+((reply->lo>>16)&255);
        observed_ms[q->id-5]=HAL_GetTick();
    }
    return ok;
}

static const YzTrackKeyIo track_io={.now_us=microseconds,.service=service,.exchange=exchange};

static void bus_init(void)
{
    MX_CAN1_Init();
    hcan1.Init.Mode=CAN_MODE_NORMAL;
    hcan1.Init.AutoRetransmission=DISABLE;
    hcan1.Init.AutoBusOff=ENABLE;
    CAN_FilterTypeDef dm={.FilterBank=0,.SlaveStartFilterBank=14,
        .FilterMode=CAN_FILTERMODE_IDMASK,.FilterScale=CAN_FILTERSCALE_32BIT,
        .FilterMaskIdHigh=0xffff,.FilterMaskIdLow=0xffff,
        .FilterFIFOAssignment=CAN_FILTER_FIFO0,.FilterActivation=ENABLE};
    CAN_FilterTypeDef wheel={.FilterBank=1,.SlaveStartFilterBank=14,
        .FilterMode=CAN_FILTERMODE_IDLIST,.FilterScale=CAN_FILTERSCALE_16BIT,
        .FilterIdLow=0x201<<5,.FilterIdHigh=0x202<<5,
        .FilterMaskIdLow=0x203<<5,.FilterMaskIdHigh=0x204<<5,
        .FilterFIFOAssignment=CAN_FILTER_FIFO1,.FilterActivation=ENABLE};
    if (HAL_CAN_Init(&hcan1)!=HAL_OK || HAL_CAN_ConfigFilter(&hcan1,&dm)!=HAL_OK ||
        HAL_CAN_ConfigFilter(&hcan1,&wheel)!=HAL_OK || HAL_CAN_Start(&hcan1)!=HAL_OK ||
        HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO1_MSG_PENDING|CAN_IT_RX_FIFO1_OVERRUN)!=HAL_OK) Error_Handler();
    HAL_NVIC_SetPriority(CAN1_RX1_IRQn,5,0);
    HAL_CAN_DeactivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING|CAN_IT_RX_FIFO0_OVERRUN);
    HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_EnableIRQ(CAN1_RX1_IRQn);
}

static bool track_registers(void)
{
    static const uint8_t ids[]={7,8,10,21,22,23};
    static const uint32_t values[]={0,0,1,0x41480000,0x41f00000,0x41200000};
    /* IDs are checked against current register reads before any enable request. */
    for (unsigned i=0;i<2;i++) for (unsigned n=0;n<sizeof ids;n++) {
        YzTrackKeyRequest q={.id=5+i,.op=2,.lo=((uint32_t)ids[n]<<24)|0x330000u|(5+i)};
        YzTrackKeyReply r;
        uint32_t expected=values[n];
        if (ids[n]==8) expected=5+i;
        if (!exchange(NULL,&q,&r) || r.lo!=q.lo || r.hi!=expected) return false;
    }
    return true;
}

static void wheel_tick(const YzRadio *radio,uint32_t now)
{
    const YzReason why=yz_io_poll(true,&wheels,&feedback);
    if (why!=YZ_OK) yz_motion_abort(&wheels,now,why);
    if (now-last_cycle<YZ_TICK_MS) return;
    last_cycle=now;
    if (yz_io_busy()) { yz_io_cancel(); yz_motion_abort(&wheels,now,YZ_TRANSPORT); }
    yz_motion_tick(&wheels,now,radio,&feedback);
    YzPreview p;
    if (!yz_motion_frames(&p,&devices,&wheels) || !yz_io_queue(&p))
        yz_motion_abort(&wheels,now,YZ_TRANSPORT);
    wheel_sample(now);
}

static void task(void *unused)
{
    (void)unused;
    TickType_t wake=xTaskGetTickCount();
    uint32_t leg_poll=0;
    bool off_seen=false;
    for (;;) {
        const bool bus_clean=service(NULL);
        const uint32_t raw=yz_manual_mailbox.input;
        const unsigned wanted=(raw>>12)&7;
        /* Reuse the sequenced keyboard parser with a dedicated input mailbox. */
        yz_dap.input=raw&~0x7000u;
        YzRadio radio;
        yz_io_read(&radio);
        radio.mode=selected?YZ_MIDDLE:YZ_DOWN;
        const uint32_t now=HAL_GetTick();
        if (!(raw&2048)) off_seen=true;
        if (wanted!=selected || wanted>=4) {
            const bool quiet=(!tracks.changed && !tracks.attempted) ||
                ((tracks.changed&tracks.restored)==tracks.changed &&
                 (tracks.attempted&tracks.disabled)==tracks.attempted &&
                 (tracks.attempted&tracks.neutral)==tracks.attempted && !tracks.retained_target);
            if (!(raw&2048) && wanted<4 && !yz_io_busy() && quiet && off_seen &&
                !wheels.core.out.active && yz_radio_neutral(&radio)) {
                yz_motion_abort(&wheels,now,YZ_INTERLOCK);
                yz_io_cancel();
                yz_track_keys_init(&tracks,&track_io);
                registered=false;
                selected=wanted;
            }
            radio.enabled=radio.proceed=false;
        }
        last_word=raw;
        uint32_t stage=1,reason=0;
        if (selected==0) {
            if (!bus_clean) {
                yz_io_cancel();
                yz_motion_abort(&wheels,now,YZ_RX_FAULT);
                radio.enabled=radio.proceed=false;
            }
            wheel_tick(&radio,now);
            stage=wheels.stage; reason=wheels.reason;
        } else if (selected==1) {
            if (!yz_io_busy()) {
                if (!registered && !radio.enabled) registered=track_registers();
                if (registered) {
                    bool was_faulted=tracks.faulted;
                    yz_track_keys_tick(&tracks,&radio,now);
                    if (!was_faulted && tracks.faulted) {
                        yz_manual_track_fault.ms=now;
                        yz_manual_track_fault.input=raw;
                        yz_manual_track_fault.before_cleanup=tracks;
                        __DMB();
                        ++yz_manual_track_fault.count;
                    }
                }
                else { stage=16; reason=31; }
            }
            if (registered) {
                stage=tracks.stage;
                reason=tracks.cleanup_reason?tracks.cleanup_reason:tracks.reason;
            }
        } else {
            /* 7/8 are visible to the operator. No enable, save or movement path. */
            stage=1; reason=30;
            if (now-leg_poll>=4 && !yz_io_busy()) {
                leg_poll=now;
                const unsigned id=selected==2?7:8;
                const YzTrackKeyRequest q={.id=id,.op=1,.lo=0xcc0000u|id};
                YzTrackKeyReply r;
                exchange(NULL,&q,&r);
            }
        }
        yz_io_report(&wheels);
        const uint32_t sa=yz_dap.status&0x300000u;
        const unsigned index=selected>=2?2:0;
        yz_manual_mailbox.position=observed[index]|((uint32_t)observed[index+1]<<16);
        yz_manual_mailbox.detail=selected | ((uint32_t)(selected>=2)<<8) |
            ((uint32_t)(now-observed_ms[index]>100)<<9) |
            ((uint32_t)(now-observed_ms[index+1]>100)<<10);
        yz_manual_mailbox.status=(yz_dap.status&0xff000000u)|sa|(reason<<8)|stage;
        yz_manual_mailbox.magic=initialized?0x594d4b31u:0;
        const TickType_t tick=xTaskGetTickCount();
        if (tick-wake>=1) wake=tick;
        vTaskDelayUntil(&wake,1);
    }
}

int main(void)
{
    HAL_Init(); yz_clock_init();
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    last_cycles=DWT->CYCCNT;
    MX_USART1_UART_Init();
    YzConfig config; YzTuning tuning;
    initialized=yz_drive_profile(&config,&tuning) && yz_motion_init(&wheels,&config,&tuning) &&
        yz_bind(&devices,&config,&hcan1,&hcan2) && yz_io_init();
    if (!initialized) Error_Handler();
    rx_queue=xQueueCreateStatic(36,sizeof(YzRxFrame),rx_storage,&rx_control);
    if (!rx_queue) Error_Handler();
    bus_init();
    yz_track_keys_init(&tracks,&track_io);
    if (!xTaskCreateStatic(task,"manual",2048,NULL,3,control_stack,&control_tcb)) Error_Handler();
    vTaskStartScheduler();
    Error_Handler();
}
