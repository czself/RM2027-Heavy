/* 独立 SRAM 程序。SYSRESETREQ 后从 SWD 载入。无 Flash 驱动、无中断、无启动工程依赖。 */
#include "stm32f407xx.h"
#include "dm_probe.h"

volatile DmReport report __attribute__((section(".report")));
#ifdef DM_POSE
_Static_assert(sizeof(DmReport) == (378 + 16 * 4 * 6 + 5 + 16) * 4, "pose report format");
#elif defined(DM_JOINT)
_Static_assert(sizeof(DmReport) == 378 * 4, "joint report format");
#else
_Static_assert(sizeof(DmReport) == 310 * 4, "report format");
#endif
static void idle(void) __attribute__((noreturn));
void run(void) __attribute__((noreturn));
__attribute__((used,section(".vectors")))
const uintptr_t vectors[16] = { 0x2001fff8u, (uintptr_t)run, (uintptr_t)idle, (uintptr_t)idle,
                                (uintptr_t)idle, (uintptr_t)idle, (uintptr_t)idle };
static void idle(void)
{
    __disable_irq();
    for (;;) __NOP();
}

static uint32_t timestamp(void) { return DWT->CYCCNT; }
static bool expired(uint32_t t, uint32_t ms) { return timestamp() - t >= ms * 84000u; }
#ifdef DM_JOINT
static uint32_t epoch;
static void drain_wheels(void)
{
    if (report.phase != 2) return;
    const uint32_t flags = CAN1->RF1R;
    if (flags & CAN_RF1R_FOVR1) {
        ++report.joint.overflow;
        CAN1->RF1R = CAN_RF1R_FOVR1;
    }
    if (!(flags & CAN_RF1R_FMP1)) return;
    CAN_FIFOMailBox_TypeDef *box = &CAN1->sFIFOMailBox[1];
    const uint32_t rir = box->RIR, dlc = box->RDTR & 15, lo = box->RDLR, hi = box->RDHR;
    CAN1->RF1R = CAN_RF1R_RFOM1;
    if (rir & 6) ++report.joint.invalid;
    else dm_record_wheel(&report.joint, rir >> 21, dlc, lo, hi, (timestamp() - epoch) / 84u);
}
#else
#define drain_wheels() ((void)0)
#endif

void delay_ms(uint32_t ms)
{
    uint32_t start = timestamp();
    while (!expired(start, ms)) drain_wheels();
}

static bool clock_start(void)
{
    /* 12 MHz HSE，84 MHz 内核，PCLK1 为 42 MHz，和底盘相同。 */
    RCC->CR |= RCC_CR_HSEON;
    for (unsigned i = 0; !(RCC->CR & RCC_CR_HSERDY); i++) if (i >= 800000) return false;
    /* 仅设置读取等待周期。Flash 保持锁定。 */
    FLASH->ACR = FLASH_ACR_LATENCY_2WS;
    if ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_2WS) return false;
    RCC->PLLCFGR = 6u | (168u << 6) | (1u << 16) | RCC_PLLCFGR_PLLSRC_HSE | (7u << 24);
    RCC->CR |= RCC_CR_PLLON;
    for (unsigned i = 0; !(RCC->CR & RCC_CR_PLLRDY); i++) if (i >= 800000) return false;
    RCC->CFGR = RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_SW_PLL;
    for (unsigned i = 0; (RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL; i++)
        if (i >= 800000) return false;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __DSB();
    return timestamp() != 0;
}

/* C 板 PF10 = ADC3_IN8，电池输入分压电阻为 200 k / 22 k。
 * 读数只供接线诊断，不作为电机电源或精确电压的证明。 */
static uint32_t battery(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOFEN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC3EN;
    (void)RCC->APB2ENR;
    GPIOF->MODER |= 3u << 20;
    ADC->CCR = ADC_CCR_ADCPRE_0;
    ADC3->SMPR2 = 7u << 24;
    ADC3->SQR3 = 8;
    ADC3->CR2 = ADC_CR2_ADON;
    delay_ms(4);
    uint32_t sum = 0;
    for (unsigned i = 0; i < 17; i++) {
        ADC3->CR2 |= ADC_CR2_SWSTART;
        uint32_t start = timestamp();
        while (!(ADC3->SR & ADC_SR_EOC)) if (expired(start, 2)) return 0xffffffffu;
        uint32_t value = ADC3->DR;
        if (i) sum += value;
    }
    ADC3->CR2 = 0;
    return sum / 16;
}

static void can_pin(GPIO_TypeDef *port, unsigned pin)
{
    unsigned bit = pin * 2;
    port->AFR[0] = (port->AFR[0] & ~(15u << (4*pin))) | (9u << (4*pin));
    port->OSPEEDR |= 3u << bit;
    port->MODER = (port->MODER & ~(3u << bit)) | (2u << bit);
}

static bool can_start(uint32_t mode)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIODEN;
    RCC->APB1ENR |= RCC_APB1ENR_CAN1EN | RCC_APB1ENR_CAN2EN;
    (void)RCC->APB1ENR;
    can_pin(GPIOD, 0);
    can_pin(GPIOD, 1);
    can_pin(GPIOB, 5);
    can_pin(GPIOB, 6);
    CAN1->MCR = CAN2->MCR = CAN_MCR_INRQ | CAN_MCR_NART | CAN_MCR_ABOM;
    uint32_t start = timestamp();
    while (!(CAN1->MSR & CAN2->MSR & CAN_MSR_INAK)) if (expired(start, 25)) return false;
    /* 42 MHz / 3 / 14 TQ。BS1=10，BS2=3。硬件不自动重发。 */
    CAN1->BTR = CAN2->BTR = mode | 2u | (9u << CAN_BTR_TS1_Pos) | (2u << CAN_BTR_TS2_Pos);
    CAN1->FMR = CAN_FMR_FINIT | (14u << 8);
    CAN1->FA1R = 0;
    CAN1->FM1R = 0;
    CAN1->FS1R = 1u | (1u << 14);
    CAN1->FFA1R = 0;
    for (unsigned i = 0; i <= 14; i += 14) {
        CAN1->sFilterRegister[i].FR1 = 0;
        CAN1->sFilterRegister[i].FR2 = 6;  /* standard, data */
    }
#ifdef DM_JOINT
    if (mode == 0) {
        /* 仅现场配置。FIFO0 收 Master 0 寄存器回复，FIFO1 收 0x200..20f。 */
        CAN1->sFilterRegister[0].FR2 = (0x7ffu << 21) | 6u;
        CAN1->sFilterRegister[1].FR1 = 0x200u << 21;
        CAN1->sFilterRegister[1].FR2 = (0x7f0u << 21) | 6u;
        CAN1->FS1R |= 2u;
        CAN1->FFA1R |= 2u;
        CAN2->BTR |= CAN_BTR_SILM;
    }
#endif
    CAN1->FA1R = CAN1->FS1R;
    CAN1->FMR &= ~CAN_FMR_FINIT;
    CAN1->MCR &= ~CAN_MCR_INRQ;
    CAN2->MCR &= ~CAN_MCR_INRQ;
    start = timestamp();
    while ((CAN1->MSR | CAN2->MSR) & CAN_MSR_INAK) if (expired(start, 25)) return false;
    return true;
}

#ifdef DM_JOINT
typedef DmTx TxStatus;
#else
typedef bool TxStatus;
#endif

static TxStatus transmit(CAN_TypeDef *dev, uint32_t lo, uint32_t hi)
{
    uint32_t op = (lo >> 16) & 255, reg = lo >> 24;
    if ((lo & 65535) < 1 || (lo & 65535) > DM_MAX) return false;
    uint32_t dlc = 4;
    if (op == DM_READ && !hi && (reg == DM_ESC || reg == DM_MASTER || reg == DM_MODE ||
        reg == DM_VERSION || reg == DM_P || reg == DM_V || reg == DM_T)) {
        /* 默认固件只包含此分支。 */
    }
#ifdef DM_POSE
    else if (dev == CAN1 && report.phase == 2 && pose_query(lo, hi))
        dlc = op == DM_REFRESH ? 8 : 4;
#endif
#ifdef DM_ALLOW_ID
    else if (op == DM_WRITE && reg == DM_ESC && hi >= 1 && hi <= DM_MAX &&
             report.phase == 4) dlc = 8;
    else if (op == DM_SAVE && reg == 1 && !hi && report.phase == 5) dlc = 4;
#endif
    else return false;
    if (!(dev->TSR & CAN_TSR_TME0)) return false;
    dev->TSR = CAN_TSR_RQCP0;
    dev->sTxMailBox[0].TDTR = dlc;
    dev->sTxMailBox[0].TDLR = lo;
    dev->sTxMailBox[0].TDHR = hi;
#ifdef DM_JOINT
    /* 不做阻塞式引脚采样。先清旧完成位，仅以本次 RQCP0 快照分类。 */
    dev->sTxMailBox[0].TIR = (0x7ffu << 21) | CAN_TI0R_TXRQ;
    const uint32_t start = timestamp();
    for (;;) {
        const uint32_t status = dev->TSR;
        if (status & CAN_TSR_RQCP0) {
            if (status & CAN_TSR_TERR0) return TX_ERROR;
            if (status & CAN_TSR_TXOK0) return TX_OK;
            if (status & CAN_TSR_ALST0) return TX_ARBITRATION;
            return TX_REJECTED;
        }
        drain_wheels();
        if (expired(start, 5)) {
            dev->TSR = CAN_TSR_ABRQ0;
            return TX_TIMEOUT;
        }
    }
#else
    GPIO_TypeDef *port = dev == CAN1 ? GPIOD : GPIOB;
    const unsigned b = dev == CAN1 ? 0 : 1;
    uint16_t trace[1024];
    bool sample = report.phase == 2 && report.samples[b] < 4096;
    dev->sTxMailBox[0].TIR = (0x7ffu << 21) | CAN_TI0R_TXRQ;
    if (sample) {
        for (unsigned i = 0; i < 1024; ++i) trace[i] = (uint16_t)port->IDR;
        unsigned tx = 0, rx = 0;
        for (unsigned i = 0; i < 1024; ++i) {
            if (!(trace[i] & (b ? 64 : 2))) ++tx;
            if (!(trace[i] & (b ? 32 : 1))) ++rx;
        }
        report.tx_low[b] += tx;
        report.rx_low[b] += rx;
        report.samples[b] += 1024;
    }
    uint32_t start = timestamp();
    while (!(dev->TSR & CAN_TSR_RQCP0)) {
        if (expired(start, 5)) {
            dev->TSR = CAN_TSR_ABRQ0;
            return false;
        }
    }
    return (dev->TSR & CAN_TSR_TXOK0) != 0;
#endif
}

#ifdef DM_JOINT
static bool submit_read(CAN_TypeDef *dev, uint32_t lo, uint32_t hi)
{
    if (report.phase != 2) return transmit(dev, lo, hi) == TX_OK; /* 内部回环 */
    if (dev != CAN1 || hi) return false;
#ifdef DM_POSE
    if (((lo >> 16) & 255u) != DM_READ && !pose_query(lo, hi)) return false;
#else
    if (((lo >> 16) & 255u) != DM_READ) return false;
#endif
    const uint32_t start = timestamp();
    DmTx status;
    for (unsigned retry = 0; ; ++retry) {
        status = transmit(dev, lo, hi);
        if (!dm_account_tx(&report.joint, status, dev->ESR, retry)) break;
        const uint32_t t = timestamp();
        while (timestamp() - t < (61u + 17u * retry) * 84u) drain_wheels();
    }
    const uint32_t us = (timestamp() - start) / 84u;
    if (us > report.joint.max_us) report.joint.max_us = us;
    return status == TX_OK;
}
#endif

bool exchange(uint32_t bus, uint32_t lo, uint32_t hi, DmReply *reply)
{
    CAN_TypeDef *dev = bus == 1 ? CAN1 : CAN2;
    const unsigned b = bus - 1;
    for (unsigned i = 0; i < 3 && (dev->RF0R & CAN_RF0R_FMP0); i++) dev->RF0R = CAN_RF0R_RFOM0;
#ifdef DM_JOINT
    if (report.phase == 2 && (dev->RF0R & CAN_RF0R_FOVR0)) ++report.errors;
#endif
    dev->RF0R = CAN_RF0R_FOVR0;
#ifdef DM_JOINT
    if (!submit_read(dev, lo, hi)) {
#else
    if (!transmit(dev, lo, hi)) {
#endif
        report.tx_fail[b]++;
        delay_ms(2);
        return false;
    }
    report.sent[b]++;
    const uint32_t wait = ((lo >> 16) & 255) == DM_SAVE ? 65 : 20;
    uint32_t start = timestamp();
    while (!expired(start, wait)) {
        drain_wheels();
        if (dev->RF0R & CAN_RF0R_FOVR0) {
            dev->RF0R = CAN_RF0R_FOVR0;
            report.errors++;
        }
        if (!(dev->RF0R & CAN_RF0R_FMP0)) continue;
        CAN_FIFOMailBox_TypeDef *box = &dev->sFIFOMailBox[0];
        uint32_t rir = box->RIR;
        DmReply r = { rir >> 21, box->RDLR, box->RDHR, box->RDTR & 15 };
        dev->RF0R = CAN_RF0R_RFOM0;
        report.rx[b]++;
        if ((rir & 6u) || (r.len != 8 && r.len != 4)) continue;
#ifdef DM_POSE
        if (((lo >> 16) & 255u) == DM_REFRESH) {
            if (r.src != 0 || r.len != 8 || (r.lo & 15u) != (lo & 15u)) continue;
            *reply = r;
            return true;
        }
#endif
        if (r.lo == lo || (((lo >> 16) & 255) == DM_WRITE &&
                          r.lo == ((lo & 0xffff0000u) | hi))) {
            *reply = r;
            return true;
        }
    }
    return false;
}

#ifdef DM_POSE
/* 全部电机共用反馈号 0，每次仅允许一个查询在途。只读，不使能或写零。 */
static void capture_pose(void)
{
    if (report.total != 4 || report.errors || report.tx_fail[0]) return;
    for (unsigned i = 0; i < 4; ++i) {
        volatile DmFound *d = &report.found[i];
        if (d->id != 5+i || d->master || d->mode != 1 || d->valid != 3) return;
        DmReply r;
        uint32_t lo = d->id | (DM_READ << 16) | (DM_TIMEOUT_RID << 24);
        if (exchange(1, lo, 0, &r) && !r.src && r.len == 8 && r.lo == lo) {
            report.timeout_valid |= 1u << i;
            report.timeout_raw[i] = r.hi;
        }
    }
    for (unsigned n = 0; n < DM_ROUNDS; ++n) {
        for (unsigned i = 0; i < 4; ++i) {
            volatile DmPose *p = &report.poses[n][i];
            const unsigned id = 5 + i;
            DmReply r;
            for (unsigned reg = DM_PM; reg <= DM_XOUT; ++reg) {
                uint32_t lo = id | (DM_READ << 16) | (reg << 24);
                if (!exchange(1, lo, 0, &r) || r.src || r.len != 8 || r.lo != lo) continue;
                if (reg == DM_PM) p->pm = r.hi;
                else p->xout = r.hi;
                p->valid |= 1u << (reg - DM_PM);
            }
            if (!p->valid || report.errors || report.tx_fail[0]) return;
        }
        /* 只测四条状态查询耗时，不等价于 MIT 控制帧回包验收。 */
        const uint32_t start = timestamp();
        static const unsigned order[] = {0, 2, 1, 3};
        for (unsigned j = 0; j < 4; ++j) {
            unsigned i = order[j], id = 5 + i;
            volatile DmPose *p = &report.poses[n][i];
            DmReply r;
            p->us = (timestamp() - epoch) / 84u;
            if (exchange(1, id | (DM_REFRESH << 16), 0, &r)) {
                p->lo = r.lo;
                p->hi = r.hi;
                p->valid |= 4;
                if ((r.lo & 255u) != id) return; /* 非失能或异常，停止采集 */
            }
            if (!(p->valid & 4) || report.errors || report.tx_fail[0]) return;
        }
        report.group_us[n] = (timestamp() - start) / 84u;
        delay_ms(20);
    }
}
#endif

/* 回环自检期间 SILM=1，CAN_TX 保持隐性。随后仅监听，再开始读寄存器。 */
static bool diagnostics(void)
{
    report.adc_bat = battery();
    if (!can_start(CAN_BTR_LBKM | CAN_BTR_SILM)) return false;
    const uint32_t test = 1u | (DM_READ << 16) | (DM_VERSION << 24);
    for (uint32_t b = 0; b < 2; b++) {
        DmReply r;
        report.loopback[b] = exchange(b + 1, test, 0, &r) &&
            r.src == 0x7ff && r.lo == test && r.len == 4;
        report.sent[b] = report.rx[b] = report.tx_fail[b] = 0;
    }
    if (!report.loopback[0] || !report.loopback[1] || !can_start(CAN_BTR_SILM)) return false;
    uint32_t last[2] = { 1, 1 };
    const uint32_t start = timestamp();
    while (!expired(start, 150)) {
        for (unsigned b = 0; b < 2; b++) {
            CAN_TypeDef *dev = b ? CAN2 : CAN1;
            uint32_t rx = b ? (GPIOB->IDR >> 5) & 1u : GPIOD->IDR & 1u;
            if (rx != last[b]) report.rx_edges[b]++;
            last[b] = rx;
            if (dev->RF0R & CAN_RF0R_FMP0) {
                uint32_t id = dev->sFIFOMailBox[0].RIR >> 21;
                dev->RF0R = CAN_RF0R_RFOM0;
                if (!report.passive[b]) report.first_id[b] = id;
                report.last_id[b] = id;
                report.passive[b]++;
            }
        }
    }
    return true;
}

void run(void)
{
    __disable_irq();
    SCB->VTOR = 0x20000000u;
    __DSB();
    __ISB();
    for (unsigned i = 0; i < sizeof report; i++) ((volatile uint8_t *)&report)[i] = 0;
    report.phase = 1;
    if (!clock_start()) report.result = NO_CLOCK;
    else if (!diagnostics() || !can_start(0)) report.result = NO_CAN;
    else {
#ifdef DM_JOINT
        epoch = timestamp();
        report.phase = 2;
#endif
        delay_ms(120);
        scan();
#ifdef DM_POSE
        capture_pose();
#if defined(YZ_DM_LEG_BENCH)
        extern void dm_leg_bench(void (*service)(void), uint32_t wheel_epoch);
        dm_leg_bench(drain_wheels, epoch);
#elif defined(YZ_DM_TRACK_BENCH)
        extern void dm_track_bench(void (*service)(void), uint32_t wheel_epoch);
        dm_track_bench(drain_wheels, epoch);
#elif defined(YZ_DM_STOP_PROBE)
        /* 仅独立构建的失能检查镜像链接此入口。dm_id 的常规目标不定义该宏。 */
        extern void dm_stop_probe(void (*service)(void), uint32_t wheel_epoch);
        dm_stop_probe(drain_wheels, epoch);
#elif defined(YZ_DM_CAPTURE)
        extern void dm_capture(void (*service)(void), uint32_t wheel_epoch);
        dm_capture(drain_wheels, epoch);
#endif
#endif
#ifdef DM_JOINT
        while (!expired(epoch, 1200)) drain_wheels();
        report.joint.duration = (timestamp() - epoch) / 84u;
        if (CAN1->RF0R & CAN_RF0R_FOVR0) ++report.errors;
#endif
#ifdef DM_ALLOW_ID
        const DmRequest req = { DM_BUS, DM_OLD, DM_NEW, DM_MST, DM_VER, DM_MODE_EXPECTED, DM_MASK };
        change(&req);
#endif
        report.esr[0] = CAN1->ESR;
        report.esr[1] = CAN2->ESR;
        CAN1->MCR |= CAN_MCR_INRQ;
        CAN2->MCR |= CAN_MCR_INRQ;
    }
    __DMB();
#if defined(YZ_DM_TRACK_BENCH) || defined(YZ_DM_PAIR_STOP) || defined(YZ_DM_LEG_BENCH)
    RCC->APB1RSTR |= RCC_APB1RSTR_CAN1RST | RCC_APB1RSTR_CAN2RST;
    RCC->APB1ENR &= ~(RCC_APB1ENR_CAN1EN | RCC_APB1ENR_CAN2EN);
    __DMB();
#endif
    report.phase = 0x59445a31;
    idle();
}
