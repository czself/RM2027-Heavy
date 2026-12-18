/* 共用 Master 0，轮询时每次只有一个请求在途。只读方向及双腿相对位移。 */
#include "preflight.h"
#if YZ_DM_CAPTURE
#include "axis.h"
/* 无标定或本次上电验收证据。默认只记录，链接器移除整个动力路径。 */
static const AxisSetup setup={
    .limits={.id=YZ_DM_CAPTURE,.direction=YZ_DM_DIRECTION}
};
#endif

#if !defined(YZ_DM_CAPTURE) || defined(YZ_DM_STOP_PROBE)
#error "Exclusive capture image required"
#endif
enum { AXIS=YZ_DM_CAPTURE, SIGN=YZ_DM_DIRECTION, GROUPS=256, PERIOD_US=3000 };
_Static_assert((AXIS==0 && SIGN==0) ||
               (AXIS>=5 && AXIS<=8 && (SIGN==1 || SIGN==-1)), "capture target");

typedef struct {
    uint32_t submit_us, rx_us, lo, hi;
} Sample;
typedef struct {
    uint32_t magic, axis;
    int32_t direction;
    uint32_t count, fault, longest_gap, timeouts[4];
    int32_t signed_codes;
    Sample events[GROUPS*4];
} Trace;
_Static_assert(sizeof(Trace)==16428, "capture ABI");
static volatile Trace *const trace=(void*)0x20006000;

void dm_capture(void (*service)(void), uint32_t wheel_epoch)
{
    trace->magic=0;
    trace->axis=AXIS;
    trace->direction=SIGN;
    trace->count=trace->longest_gap=0;
    trace->signed_codes=0;
    for (unsigned i=0;i<4;i++) trace->timeouts[i]=report.timeout_raw[i];
    trace->fault=1;
    if (!inventory(wheel_epoch)) return;
    const uint32_t start=DWT->CYCCNT;
    /* 单轴目标放首位。双腿观察时先后采 7、8，保留两者各自的接收时间。 */
    const unsigned first=AXIS ? AXIS-5 : 2;
    for (unsigned n=0;n<GROUPS;n++) {
        while (DWT->CYCCNT-start < n*PERIOD_US*84u) service();
        for (unsigned slot=0;slot<4;slot++) {
            const unsigned i=(first+slot)%4;
            const unsigned idx=4*n+slot;
            volatile Sample *s=&trace->events[idx];
            trace->fault=2;
            if (!clean(wheel_epoch) || (CAN1->RF0R & CAN_RF0R_FMP0)) return;
            uint32_t before=report.rx[0];
            DmReply r;
            trace->fault=3;
            s->submit_us=(DWT->CYCCNT-start)/84u;
            if (!exchange(1,0x00cc0005u+i,0,&r)) return;
            s->rx_us=(DWT->CYCCNT-start)/84u;
            s->lo=r.lo;
            s->hi=r.hi;
            trace->count=idx+1;
            trace->fault=4;
            if (r.len!=8 || r.src || (r.lo&255)!=5+i || report.rx[0]!=before+1 ||
                !clean(wheel_epoch)) return;
            trace->fault=5;
            if (n) {
                uint32_t gap=s->rx_us-trace->events[idx-4].rx_us;
                if (gap>trace->longest_gap) trace->longest_gap=gap;
                if (!gap || gap>4000) return;
            }
            if (SIGN && slot==0) {
                trace->signed_codes=SIGN*((int)code(r.lo)-(int)code(trace->events[0].lo));
            }
        }
        trace->fault=6;
        if (DWT->CYCCNT-start >= (n+1)*PERIOD_US*84u) return;
    }
    trace->fault=0;
    __DMB();
    trace->magic=0x595a4331;
#if YZ_DM_CAPTURE
    if (setup.cutoff_checked && setup.watchdog_checked &&
        setup.supported && setup.clearance_checked)
        dm_axis_run(&setup,service,wheel_epoch);
#endif
}
