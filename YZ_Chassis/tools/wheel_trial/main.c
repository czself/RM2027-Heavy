/* 四轮 SRAM 短测专用。复用监听阶段的时钟、引脚、CAN 过滤器及 DWT。
 * 不具备独立上电初始化，禁止并入常驻固件。 */
#ifndef YZ_WHEEL_TRIAL_RAM
#error "Build the volatile trial separately with tools/wheel_trial/build.sh"
#endif
#include "stm32f407xx.h"
#include "bench.h"
#include <stddef.h>
#include <stdint.h>
typedef struct {
    uint32_t ms, stage;
    int16_t set[4], cmd[4], rpm[4], current[4];
} Record;
typedef struct {
    uint32_t id, ms, gate, stage, reason, eligible, faults, phase;
    uint32_t good, bad, lost, breaks, stamp, bits, uart, overflow;
    uint32_t can, other, group, esr, btr, gpio, tx, failed;
    uint32_t zero, drive, first, last, fired, ended, length, maxlag;
    int32_t peak_cmd, peak_rpm, peak_i, start_enc, end_enc, smallest, largest, travel;
    int32_t rc[4], peaks[4];
    Wheel w[4];
    Record data[750];
} Report;
_Static_assert(sizeof(Wheel) == 32 && sizeof(Record) == 40 && offsetof(Report, data) == 320,
               "format");
static volatile Report logbuf __attribute__((section(".log")));
static Bench b;
static uint32_t pending, submitted, last_tx;
static bool online;
static void trap(void)
{
    __disable_irq();
    if ((RCC->APB1ENR & RCC_APB1ENR_CAN1EN) != 0) CAN1->TSR = CAN_TSR_ABRQ0;
    for (;;)
        __NOP();
}
extern uint32_t _sbss, _ebss;
void start(void);
__attribute__((used, section(".vectors")))
const uintptr_t vectors[16] = {0x2001fff8u,     (uintptr_t)start, (uintptr_t)trap, (uintptr_t)trap,
                               (uintptr_t)trap, (uintptr_t)trap,  (uintptr_t)trap};
static bool mode(bool active)
{
    if (!active) GPIOD->MODER &= ~12u;
    CAN1->MCR = CAN_MCR_INRQ | CAN_MCR_NART;
    const uint32_t t = DWT->CYCCNT;
    while (!(CAN1->MSR & CAN_MSR_INAK))
        if (DWT->CYCCNT - t > 168000u) return false;
    CAN1->BTR = 0x00290002u | (active ? 0u : CAN_BTR_SILM);
    CAN1->MCR = CAN_MCR_NART;
    while (CAN1->MSR & CAN_MSR_INAK)
        if (DWT->CYCCNT - t > 336000u) return false;
    if (active) {
        if (CAN1->BTR != 0x00290002u || (CAN1->TSR & CAN_TSR_TME) != CAN_TSR_TME) return false;
        GPIOD->AFR[0] = (GPIOD->AFR[0] & ~240u) | (9u << 4);
        GPIOD->OSPEEDR |= 12u;
        GPIOD->MODER = (GPIOD->MODER & ~12u) | 8u;
    }
    return true;
}
static void serial(uint32_t ms, uint32_t us)
{
    static uint8_t packet[25];
    static uint32_t last, count;
    uint32_t sr = USART3->SR;
    if (sr & (USART_SR_RXNE | 15u)) {
        uint32_t data = USART3->DR;
        if (sr & 15u) {
            ++logbuf.uart;
            count = 0;
            yz_radio_offline(&b.radio);
            return;
        }
        if (us - last > 1000) count = 0;
        if (count < 25) packet[count] = (uint8_t)data;
        if (count < 26) ++count;
        last = us;
    }
    if (count && us - last > 500) {
        yz_radio_feed(&b.radio, packet, count, ms);
        count = 0;
    }
}
static int signed16(uint32_t x)
{
    return x < 32768u ? (int)x : (int)x - 65536;
}
static void feedback(uint32_t ms)
{
    uint32_t f = CAN1->RF0R;
    if (f & CAN_RF0R_FOVR0) {
        CAN1->RF0R = CAN_RF0R_FOVR0;
        ++logbuf.overflow;
        b.faults |= 1;
    }
    if (!(f & CAN_RF0R_FMP0)) return;
    const CAN_FIFOMailBox_TypeDef *p = &CAN1->sFIFOMailBox[0];
    uint32_t id = p->RIR >> 21, dlc = p->RDTR & 15u, a = p->RDLR, h = p->RDHR;
    CAN1->RF0R = CAN_RF0R_RFOM0;
    ++logbuf.can;
    if (id < 0x201 || id > 0x204) {
        ++logbuf.other;
        if (id == 0x200 || id == 0x1ff || (id >= 5 && id <= 8)) {
            ++logbuf.group;
            b.faults |= 2;
        }
        return;
    }
    uint32_t i = id - 0x201;
    Wheel *w = &b.w[i];
    uint32_t q = (a & 255u) * 256u + ((a >> 8) & 255u);
    if (q >= 8192 || dlc != 8) {
        b.faults |= 4;
        return;
    }
    if (w->n) {
        uint32_t gap = ms - w->stamp;
        if (gap > w->gap) w->gap = gap;
        if (gap > 5 && b.stage >= WAIT_SA && b.stage < ZERO) b.faults |= 8;
        w->travel += ((q - w->angle + 4096) & 8191) - 4096;
    }
    ++w->n;
    w->stamp = ms;
    w->angle = q;
    w->rpm = signed16(((a >> 16) & 255u) * 256u + (a >> 24));
    w->current = signed16((h & 255u) * 256u + ((h >> 8) & 255u));
    w->temp = (h >> 16) & 255u;
    if (b.stage == RUN || b.stage == ZERO) {
        if (w->rpm > logbuf.peaks[i] || w->rpm < -logbuf.peaks[i])
            logbuf.peaks[i] = w->rpm < 0 ? -w->rpm : w->rpm;
        if (i == 0) {
            if (w->rpm < logbuf.smallest) logbuf.smallest = w->rpm;
            if (w->rpm > logbuf.largest) logbuf.largest = w->rpm;
            if (w->rpm < logbuf.peak_rpm) logbuf.peak_rpm = w->rpm;
            if (w->current < logbuf.peak_i) logbuf.peak_i = w->current;
        }
        if (b.stage == RUN &&
            (w->current > 1650 || w->current < -1650 || w->rpm > 620 || w->rpm < -620))
            b.faults |= 16;
    }
}
static void status(uint32_t us)
{
    if (!pending) return;
    const uint32_t tsr = CAN1->TSR;
    if (tsr & CAN_TSR_RQCP0) {
        if (!(tsr & CAN_TSR_TXOK0)) {
            ++logbuf.failed;
            b.faults |= 32;
        } else if (pending == 2)
            ++logbuf.drive;
        else
            ++logbuf.zero;
        CAN1->TSR = CAN_TSR_RQCP0;
        pending = 0;
    } else if (us - submitted >= 1300) {
        CAN1->TSR = CAN_TSR_ABRQ0;
        b.faults |= 64;
    }
}
static void send(uint32_t ms, uint32_t us)
{
    if (!online || pending || !(CAN1->TSR & CAN_TSR_TME0)) return;
    uint32_t lo = 0, hi = 0;
    int cmd = 0;
    if (b.stage == RUN && !b.faults && b.fired_once && ms - b.fired < RUN_MS && b.radio.valid &&
        b.radio.enabled && ms - b.radio.stamp_ms < 45 && b.last_update == ms) {
        for (unsigned i = 0; i < 4; ++i) {
            if (ms - b.w[i].stamp > 5 || b.amps[i] > CAP || b.amps[i] < -CAP) {
                b.faults |= 128;
                return;
            }
            int v = b.amps[i];
            if (v < 0) v = -v;
            if (v > cmd) cmd = v;
        }
        lo = pair(b.amps[0], b.amps[1]);
        hi = pair(b.amps[2], b.amps[3]);
    }
    CAN_TxMailBox_TypeDef *mail = &CAN1->sTxMailBox[0];
    mail->TIR = 0x200u << 21;
    mail->TDTR = 8;
    mail->TDLR = lo;
    mail->TDHR = hi;
    __DMB();
    if (mail->TDHR != hi || mail->TDLR != lo || mail->TIR != (0x200u << 21) ||
        (mail->TDTR & 15u) != 8) {
        b.faults |= 128;
        return;
    }
    mail->TIR = (0x200u << 21) | CAN_TI0R_TXRQ;
    submitted = us;
    pending = cmd ? 2 : 1;
    last_tx = ms;
    ++logbuf.tx;
    if (cmd) {
        if (!logbuf.first) logbuf.first = ms;
        logbuf.last = ms;
        if (cmd > logbuf.peak_cmd) logbuf.peak_cmd = cmd;
    }
}
static void snapshot(uint32_t ms)
{
    logbuf.stage = b.stage;
    logbuf.reason = b.reason;
    logbuf.eligible = b.eligible;
    logbuf.faults = b.faults;
    logbuf.phase = online;
    logbuf.good = b.radio.good;
    logbuf.bad = b.radio.bad;
    logbuf.lost = b.radio.lost;
    logbuf.breaks = b.radio.breaks;
    logbuf.stamp = b.radio.stamp_ms;
    logbuf.bits = b.radio.valid | (b.radio.enabled << 1) | (b.radio.proceed << 2) |
                  (b.radio.mode << 3) | (b.radio.height << 5);
    logbuf.rc[0] = (int)(b.radio.forward * 1000);
    logbuf.rc[1] = (int)(b.radio.left * 1000);
    logbuf.rc[2] = (int)(b.radio.yaw * 1000);
    logbuf.rc[3] = (int)(b.radio.extend * 1000);
    logbuf.esr = CAN1->ESR;
    logbuf.btr = CAN1->BTR;
    logbuf.gpio = GPIOD->MODER;
    logbuf.fired = b.fired;
    logbuf.ended = b.ended;
    for (unsigned i = 0; i < 4; ++i)
        logbuf.w[i] = b.w[i];
    if (b.fired_once && b.stage < LOCK) {
        logbuf.end_enc = b.w[0].angle;
        logbuf.travel = (int32_t)(b.w[0].travel - b.start_angle);
        if ((b.stage == RUN || ms - b.since < 240) && !((ms - b.fired) % 16) &&
            logbuf.length < 750) {
            Record r = {.ms = ms, .stage = b.cycles * 100 + b.stage * 10 + b.direction};
            for (unsigned j = 0; j < 4; ++j) {
                r.set[j] = b.stage == RUN ? (int16_t)b.core.out.rotor_rpm[j] : 0;
                r.cmd[j] = b.amps[j];
                r.rpm[j] = b.w[j].rpm;
                r.current[j] = b.w[j].current;
            }
            logbuf.data[logbuf.length] = r;
            __DMB();
            ++logbuf.length;
        }
    }
    logbuf.ms = ms;
}
void start(void)
{
    __disable_irq();
    SCB->VTOR = 0x20000000;
    __DSB();
    __ISB();
    for (volatile uint32_t *v = &_sbss; v < &_ebss; ++v)
        *v = 0;
    for (unsigned i = 0; i < sizeof logbuf; ++i)
        ((volatile uint8_t *)&logbuf)[i] = 0;
    if (RCC->CFGR != 0x940au || RCC->PLLCFGR != 0x04402a06u ||
        (RCC->APB1ENR & 0x06040000u) != 0x02040000u || (GPIOD->MODER & 15u) != 2 ||
        CAN1->BTR != 0x80290002u || (CAN1->TSR & CAN_TSR_TME) != CAN_TSR_TME || !bench_init(&b))
        trap();
    USART3->CR1 = 0;
    USART3->CR2 = 0x2000;
    USART3->CR3 = 0;
    USART3->BRR = 420;
    (void)USART3->SR;
    (void)USART3->DR;
    USART3->CR1 = USART_CR1_UE | USART_CR1_M | USART_CR1_PCE | USART_CR1_RE;
    for (unsigned i = 0; i < 8 && (CAN1->RF0R & 3); ++i)
        CAN1->RF0R = CAN_RF0R_RFOM0;
    CAN1->RF0R = CAN_RF0R_FOVR0;
    logbuf.id = 0x595a4631u;
    uint32_t base = DWT->CYCCNT, ms = 0, us = 0, next = 1000;
    for (;;) {
        const uint32_t elapsed = (DWT->CYCCNT - base) / 168u;
        base += elapsed * 168u;
        us += elapsed;
        serial(ms, us);
        feedback(ms);
        status(us);
        if ((int32_t)(us - next) < 0) continue;
        if (elapsed > logbuf.maxlag) logbuf.maxlag = elapsed;
        if (us - next >= 1000 || (CAN1->ESR & 7u)) b.faults |= 256;
        next += 1000;
        ++ms;
        bool requested = logbuf.gate == 0x5a0442a5u;
        if (logbuf.gate) logbuf.gate = 0;
        unsigned old = b.stage;
        bench_step(&b, ms, requested);
        if (b.stage == NEUTRAL && old == WAIT_SA) {
            online = mode(true);
            if (!online) {
                b.faults |= 512;
                finish(&b, ms, HARDWARE);
                mode(false);
            }
        }
        if (b.stage == RUN && old != RUN) {
            logbuf.start_enc = b.w[0].angle;
            if (!online || logbuf.zero < 40 || logbuf.failed) finish(&b, ms, BUS);
        }
        if (old == RUN && b.stage != RUN && pending == 2) CAN1->TSR = CAN_TSR_ABRQ0;
        if (online && b.stage == LOCK) {
            if (pending) CAN1->TSR = CAN_TSR_ABRQ0;
            online = false;
            if (!mode(false)) b.faults |= 1024;
        }
        if (online && ((b.stage == RUN && ms == b.last_update) ||
                       (b.stage != RUN && (ms - last_tx >= PERIOD || old == RUN))))
            send(ms, us);
        snapshot(ms);
    }
}
