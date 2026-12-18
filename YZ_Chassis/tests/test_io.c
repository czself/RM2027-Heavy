#include "board/drive/yz_io.h"
#include "can.h"
#include "dma.h"
#include "usart.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;
#define CHECK(expr) do { ++checks; if (!(expr)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expr); exit(1); } } while (0)

static CAN_TypeDef hw[2];
CAN_HandleTypeDef hcan1 = {.Instance = hw}, hcan2 = {.Instance = hw+1};
UART_HandleTypeDef huart3;
static DMA_HandleTypeDef dma;
static uint8_t *rx;
static unsigned tick, event_type, requests, busy[2], sent[2], aborted[2];
static unsigned last_id[2];
static bool fail_arm, fail_tx;

uint32_t HAL_GetTick(void) { return tick; }
void MX_DMA_Init(void) { dma.State = HAL_DMA_STATE_READY; }
void MX_USART3_UART_Init(void)
{
    CHECK(dma.State == HAL_DMA_STATE_READY);
    huart3.hdmarx = &dma;
    huart3.RxState = HAL_UART_STATE_READY;
}
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *u)
{
    CHECK(u == &huart3 && u->Init.BaudRate == 100000 && u->Init.WordLength == UART_WORDLENGTH_9B);
    CHECK(u->Init.Mode == UART_MODE_RX && u->Init.StopBits == 2 && u->Init.Parity == UART_PARITY_EVEN);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *u, uint8_t *buf, uint16_t size)
{
    CHECK(u == &huart3 && size == 51);
    ++requests;
    if (fail_arm) return HAL_ERROR;
    dma.half_interrupt = 1;
    rx = buf;
    return HAL_OK;
}
unsigned HAL_UARTEx_GetRxEventType(const UART_HandleTypeDef *u)
{
    CHECK(u == &huart3);
    return event_type;
}
static unsigned index_of(const CAN_HandleTypeDef *c)
{
    CHECK(c == &hcan1 || c == &hcan2);
    return c == &hcan1 ? 0 : 1;
}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *c)
{
    return busy[index_of(c)] ? 2 : 3;
}
uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef *c, uint32_t mailbox)
{
    return busy[index_of(c)] & mailbox;
}
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *c, uint32_t mailbox)
{
    const unsigned b = index_of(c);
    CHECK(busy[b] == mailbox);
    /* ABRQ 完成前邮箱仍然在途。 */
    ++aborted[b];
    return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, const CAN_TxHeaderTypeDef *h,
                                       const uint8_t *d, uint32_t *mailbox)
{
    unsigned b = index_of(can);
    CHECK(!busy[b] && h->RTR == CAN_RTR_DATA && h->IDE == CAN_ID_STD);
    if (h->StdId==0x7ff) CHECK(h->DLC==4 && d[2]==0x33);
    else CHECK(h->DLC == 8 && (h->StdId == d[0] + 0x100u || h->StdId == 0x200 ||
                               (h->StdId >= 5 && h->StdId <= 8)));
    if (fail_tx) return HAL_ERROR;
    last_id[b] = h->StdId;
    *mailbox = 1u << (sent[b]++ % 3);
    busy[b] = *mailbox;
    hw[b].TSR = 0;
    return HAL_OK;
}
static void complete(unsigned b)
{
    CHECK(busy[b]);
    hw[b].TSR = busy[b] == 1 ? CAN_TSR_TXOK0 : busy[b] == 2 ? CAN_TSR_TXOK1 : CAN_TSR_TXOK2;
    busy[b] = 0;
}

#if YZ_DAP_KEYBOARD
#include "yz_keyboard.h"
#if YZ_MANUAL_KEYS
static void receive_test(void)
{
    YzRadio r;
    YzMotion m={.mode=YZ_DOWN,.stage=YZ_DRIVE};
    m.core.cfg.groups=YZ_WHEELS;
    m.core.state=YZ_RUNNING;
    YzFeedback fb={0};
    const YzPreview batch={.count=1,.frame={{.bus=1,.dlc=8,.id=0x200}}};
    /* The manual image receives no UART frames and does not start DBUS DMA. */
    CHECK(yz_io_init() && !requests && !rx && !yz_dap.magic);
    yz_io_report(&m);
    CHECK(yz_dap.magic==0x594b3204);
    yz_dap.input=1u<<24;
    yz_io_read(&r);
    yz_io_report(&m);
    CHECK(r.valid && r.keyboard && !r.enabled && yz_radio_neutral(&r));
    CHECK(((yz_dap.status>>20)&3)==3 && !requests && !rx);
    yz_dap.input=(2u<<24)|YK_ARM;
    yz_io_read(&r);
    CHECK(r.valid && r.enabled && yz_radio_neutral(&r));
    yz_dap.input=(3u<<24)|YK_ARM|YK_SPACE|YK_W;
    yz_io_read(&r);
    CHECK(r.valid && r.enabled && r.proceed && r.forward>0 && !r.left && !r.yaw);
    m.breaks=r.breaks;
    CHECK(yz_io_queue(&batch));
    /* The desktop's Esc/X path produces a fresh off frame. It cancels even
     * an already queued batch before any CAN output is submitted. */
    yz_dap.input=4u<<24;
    CHECK(yz_io_poll(true,&m,&fb)==YZ_INTERLOCK && !yz_io_busy() && !sent[0]);
    yz_io_read(&r);
    CHECK(r.valid && !r.enabled && yz_radio_neutral(&r));
    yz_dap.input=(5u<<24)|YK_ARM;
    yz_io_read(&r);
    CHECK(r.valid && r.enabled && yz_radio_neutral(&r));
    yz_dap.input=(6u<<24)|YK_ARM|YK_SPACE|YK_W;
    yz_io_read(&r);
    CHECK(r.valid && r.enabled && r.proceed && r.forward>0);
    m.breaks=r.breaks;
    tick+=YZ_RADIO_TIMEOUT_MS-1;
    yz_io_read(&r);
    CHECK(r.valid && r.enabled && r.proceed);
    CHECK(yz_io_queue(&batch));
    ++tick;
    m.last_ms=tick;
    CHECK(yz_io_poll(true,&m,&fb)==YZ_LINK && !yz_io_busy() && !sent[0]);
    yz_io_read(&r);
    CHECK(!r.valid && !r.enabled && !r.proceed && !r.forward);
    /* An armed frame cannot recover from the stale stream by itself. */
    yz_dap.input=(7u<<24)|YK_ARM;
    yz_io_read(&r);
    CHECK(!r.valid && !r.enabled);
    yz_dap.input=8u<<24;
    yz_io_read(&r);
    CHECK(r.valid && !r.enabled);
    yz_dap.input=(9u<<24)|YK_ARM;
    yz_io_read(&r);
    CHECK(r.valid && r.enabled && yz_radio_neutral(&r));
    CHECK(!requests && !rx);
}
#else
#include "field_samples.h"

static void remote(const uint8_t *data)
{
    memcpy(rx, data, ET08_FRAME_BYTES);
    HAL_UARTEx_RxEventCallback(&huart3, ET08_FRAME_BYTES);
}
static void receive_test(void)
{
    YzRadio r;
    YzMotion m = {.mode = YZ_DOWN, .stage = YZ_DRIVE};
    m.core.cfg.groups = YZ_WHEELS;
    m.core.state = YZ_RUNNING;
    YzFeedback fb = {0};
    CHECK(yz_io_init() && requests == 1 && rx && !yz_dap.magic);
    yz_io_report(&m);
    CHECK(yz_dap.magic == 0x594b3204);
    remote(sa_high);
    yz_io_read(&r);
    yz_io_report(&m);
    CHECK(!r.valid && ((yz_dap.status >> 20) & 3) == 1);
    remote(rest);
    yz_io_read(&r);
    remote(sa_mid);
    yz_io_read(&r);
    remote(sa_high);
    yz_dap.input = (1u << 24) | (YK_STEP_200 << 12);
    yz_io_read(&r);
    CHECK(!r.valid);
    yz_dap.input = (2u << 24);
    yz_io_read(&r);
    CHECK(r.valid && !r.enabled);
    yz_dap.input = (3u << 24) | YK_ARM;
    yz_io_read(&r);
    CHECK(r.valid && r.enabled);
    m.breaks = r.breaks;
    YzPreview batch = {.count = 1, .frame = {{.bus = 1, .dlc = 8, .id = 0x200}}};
    CHECK(yz_io_queue(&batch));
    yz_dap.input = (4u << 24);
    CHECK(yz_io_poll(true, &m, &fb) == YZ_INTERLOCK && !yz_io_busy() && !sent[0]);
    yz_dap.input = (5u << 24) | YK_ARM;
    yz_io_read(&r);
    CHECK(r.enabled);
    m.breaks = r.breaks;
    tick += YZ_RADIO_TIMEOUT_MS - 1;
    remote(sa_high);
    ++tick;
    m.last_ms = tick;
    CHECK(yz_io_queue(&batch));
    CHECK(yz_io_poll(true, &m, &fb) == YZ_LINK && !yz_io_busy() && !sent[0]);
    yz_dap.input = (6u << 24) | YK_ARM;
    yz_io_read(&r);
    CHECK(!r.valid);
    yz_dap.input = 7u << 24;
    yz_io_read(&r);
    yz_dap.input = (8u << 24) | YK_ARM;
    yz_io_read(&r);
    CHECK(r.enabled);
    m.breaks = r.breaks;
    CHECK(yz_io_queue(&batch));
    memcpy(rx, rest, 25);
    memcpy(rx+25, sa_high, 25);
    HAL_UARTEx_RxEventCallback(&huart3, 50);
    CHECK(yz_io_poll(true, &m, &fb) == YZ_LINK && !yz_io_busy() && !sent[0]);
    yz_io_read(&r);
    CHECK(!r.valid && !r.enabled);
    remote(rest);
    yz_io_read(&r);
    remote(sa_high);
    yz_dap.input = (9u << 24) | YK_ARM;
    yz_io_read(&r);
    CHECK(!r.valid && !r.enabled);
    yz_dap.input = 10u << 24;
    yz_io_read(&r);
    yz_dap.input = (11u << 24) | YK_ARM;
    yz_io_read(&r);
    CHECK(r.enabled);
    remote(lost);
    yz_io_read(&r);
    CHECK(!r.valid && !r.enabled);
    remote(rest);
    yz_io_read(&r);
    remote(sa_high);
    yz_dap.input = 12u << 24;
    yz_io_read(&r);
    tick += YZ_RADIO_TIMEOUT_MS;
    yz_dap.input = (13u << 24) | YK_ARM;
    yz_io_read(&r);
    CHECK(!r.valid && !r.enabled);
}
#endif
#else
static void receive_test(void)
{
    CHECK(yz_io_init());
    CHECK(rx && !dma.half_interrupt && requests == 1);
    /* Independent raw fixture: 4 sticks centred, CH5=CH6=151, others zero. */
    static const uint8_t raw[25] = {
        15, 0, 4, 32, 0, 1, 120, 137, 75, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    };
    memcpy(rx, raw, 25);
    event_type = HAL_UART_RXEVENT_HT;
    HAL_UARTEx_RxEventCallback(&huart3, 25);
    CHECK(requests == 1);
    event_type = 0;
    tick = 15;
    HAL_UARTEx_RxEventCallback(&huart3, 25);
    YzRadio radio;
    yz_io_read(&radio);
    CHECK(radio.valid && !radio.enabled && !radio.proceed && radio.mode == YZ_DOWN);
    CHECK(radio.height == YZ_DOWN && !radio.forward && !radio.left && !radio.yaw && !radio.extend);
    CHECK(radio.stamp_ms == 15 && !dma.half_interrupt);
    memcpy(rx + 25, raw, 25);
    rx[23] = 8;
    HAL_UARTEx_RxEventCallback(&huart3, 50);
    yz_io_read(&radio);
    CHECK(radio.valid && radio.breaks == 1 && radio.good == 2);
    HAL_UARTEx_RxEventCallback(&huart3, 51);
    yz_io_read(&radio);
    CHECK(radio.bad == 1 && !radio.valid && radio.breaks == 2);
    fail_arm = true;
    HAL_UART_ErrorCallback(&huart3);
    yz_io_read(&radio);
    CHECK(!radio.valid && radio.breaks == 3);
    unsigned before = requests;
    fail_arm = false;
    yz_io_read(&radio);
    CHECK(requests == before + 1 && !radio.valid && !dma.half_interrupt);
}

#endif
/* 独立测试邮箱调度时不运行控制器，使用无输出状态。 */
static bool poll_transport(bool send)
{
    const YzMotion idle = {.last_ms = tick};
    return yz_io_poll(send, &idle, &(YzFeedback){0}) == YZ_OK;
}

#if YZ_FIELD_BOARD
#include "board/drive/yz_link.h"
TestClock field_clock;
uint32_t SystemCoreClock;
static unsigned queued_rx;
uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef *c, uint32_t fifo)
{
    CHECK(c==&hcan1 && !fifo);
    return queued_rx;
}

int main(void)
{
    YzMotion m={.stage=YZ_PREFLIGHT,.mode=YZ_MIDDLE,.height=YZ_DOWN};
    m.core.cfg.field.mode=YZ_PAIR_FREE;
    m.core.cfg.groups=YZ_WHEELS|YZ_LEGS;
    YzFeedback fb={0};
    YzRadio r;
    YzPreview q={.count=4,.serial_master_zero=true};
    const unsigned order[]={5,7,6,8};
    for (unsigned i=0;i<4;i++) {
        fb.wheel[i].valid=fb.encoder[i].valid=true;
        q.frame[i]=(YzFrame){.id=0x7ff,.bus=1,.dlc=4,.data={order[i],0,0x33,8}};
    }
    CHECK(yz_io_init());
    CHECK(!yz_io_bind_field(&m,&fb));
    SystemCoreClock=168000000;
    CHECK(yz_io_bind_field(&m,&fb) && !yz_io_bind_field(&m,&fb));
    yz_io_report(&m);
    CHECK(yz_dap.magic==0x594b3301u);
    remote(rest); yz_io_read(&r);
    remote(sa_high);
    uint32_t word=1u<<24 | 1u<<12;
    yz_dap.input=word;
    yz_io_read(&r);
    CHECK(r.valid && !r.enabled);
    yz_dap.input=(word+=1u<<24)|YK_ARM;
    yz_io_read(&r);
    CHECK(r.enabled && r.mode==YZ_MIDDLE);
    m.breaks=r.breaks;
    CHECK(yz_io_queue(&q));
    CHECK(yz_io_poll(true,&m,&fb)==YZ_TRANSPORT && !sent[0]); /* no NART */
    hw[0].MCR=CAN_MCR_NART;
    CHECK(yz_io_queue(&q));
    queued_rx=1;
    CHECK(yz_io_poll(true,&m,&fb)==YZ_OK && !sent[0]);
    queued_rx=0;
    CHECK(yz_io_poll(true,&m,&fb)==YZ_OK && sent[0]==1);
    hw[0].TSR=5; busy[0]=0; DWT->CYCCNT+=20000;
    CHECK(yz_io_poll(true,&m,&fb)==YZ_OK && sent[0]==1); /* ALST only */
    for (unsigned i=0;i<4;i++) {
        CHECK(yz_io_poll(true,&m,&fb)==YZ_OK && busy[0] && last_id[0]==0x7ff);
        unsigned box=busy[0];
        complete(0);
        hw[0].TSR|=box==1 ? 1 : box==2 ? 256 : 65536;
        DWT->CYCCNT+=20000;
        CHECK(yz_io_poll(true,&m,&fb)==YZ_OK && !busy[0]);
        YzFrame a={.dlc=8,.bus=1,.data={order[i],0,0x33,8,order[i]}};
        DWT->CYCCNT+=42000;
        CHECK(yz_io_dm_reply(&a,tick)==YZ_OK);
    }
    CHECK(fb.receipt.kind==YZ_BATCH_REG && fb.receipt.mask==15 && !yz_io_busy());
    CHECK(yz_io_queue(&q));
    CHECK(yz_io_poll(true,&m,&fb)==YZ_OK && busy[0]);
    yz_dap.input=(word+=1u<<24);
    CHECK(yz_io_poll(true,&m,&fb)==YZ_OK && aborted[0] && yz_io_busy());
    CHECK(!yz_io_queue(&q));
    complete(0);
    CHECK(yz_io_poll(true,&m,&fb)==YZ_OK && !yz_io_busy() && !fb.receipt.mask);
    yz_io_read(&r);
    CHECK(r.valid && !r.enabled);
    yz_dap.input=(word+=1u<<24)|YK_ARM;
    yz_io_read(&r);
    m.breaks=r.breaks;
    CHECK(yz_io_queue(&q));
    remote(lost);
    CHECK(yz_io_poll(true,&m,&fb)==YZ_LINK && !yz_io_busy());
    printf("field board IO %u assertions\n",checks);
    return 0;
}
#elif YZ_STANDALONE_WHEELS
int main(void)
{
    receive_test();
    YzPreview batch = {.count = 1, .frame = {{.bus = 1, .dlc = 8, .id = 0x200}}};
    YzFrame *w = batch.frame;
    for (unsigned i = 0; i <= 0x7ff; ++i) {
        w->id = i;
        if (i != 0x200) CHECK(!yz_io_queue(&batch));
    }
    w->id = 0x200;
    w->bus = 2;
    CHECK(!yz_io_queue(&batch));
    w->bus = 1;
    batch.count = 2;
    CHECK(!yz_io_queue(&batch));
    batch.count = 1;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        for (int sign = -1; sign <= 1; sign += 2) {
            uint16_t raw = (uint16_t)(sign * 981);
            w->data[i*2] = raw >> 8;
            w->data[i*2+1] = raw;
            CHECK(!yz_io_queue(&batch));
            raw = (uint16_t)(sign * 980);
            w->data[i*2] = raw >> 8;
            w->data[i*2+1] = raw;
            CHECK(yz_io_queue(&batch) && poll_transport(true));
            complete(0);
            CHECK(poll_transport(false) && !yz_io_busy());
        }
    }
    CHECK(sent[0] == 8 && !sent[1]);
    printf("PASS: standalone TX allowlist, +/-980 limits and input, %u checks\n", checks);
    return 0;
}
#else
enum Fault { DM_TRIP, LOST, BAD, DISABLE, GAP, STICK, RECENTRED, DOUBLE, PENDING, LATE,
             ANGLE_GAP, OLD_LEG };

static void mid_batch(enum Fault fault, bool starting)
{
    const uint8_t high[25] = {15,0,4,32,0,0x23,0x58,0xdd,0x4b,0x8c,0x28,0x2c,
                               0,4,32,0,1,8,64,0,2,16,128,0,0};
    tick += 150;
    memcpy(rx, high, sizeof high);
    HAL_UARTEx_RxEventCallback(&huart3, 25);
    YzRadio r;
    yz_io_read(&r);
    CHECK(r.valid && r.enabled && yz_radio_neutral(&r));
    YzMotion m = {.stage = starting ? YZ_STARTING : YZ_DRIVE, .mode = YZ_DOWN,
        .height = YZ_DOWN, .last_ms = tick, .breaks = r.breaks,
        .stick_events = r.stick_events, .pauses = r.pauses};
    m.core.cfg.groups = YZ_ALL;
    m.core.cfg.track[0] = (YzDm){{1,5,1},0,{12.5f,30,10}};
    m.core.state = starting ? YZ_IDLE : YZ_RUNNING;
    m.core.out.active = starting ? 0 : YZ_ALL;
    YzFeedback fb = {0};
    if (fault == ANGLE_GAP || fault == OLD_LEG) {
        m.core.cfg.loops.enabled = true;
        for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
            fb.encoder[i].valid = true;
            fb.wheel[i].stamp_ms = tick;
        }
        for (unsigned i = 0; i < YZ_SIDES; ++i)
            fb.track[i].stamp_ms = fb.leg[i].stamp_ms = tick;
    }
    const unsigned ids[] = {0x200, 5, 7, 6, 8};
    YzPreview q = {.count = 5, .serial_master_zero = true};
    for (unsigned i = 0; i < 5; ++i) {
        q.frame[i] = (YzFrame){.bus = 1, .dlc = 8, .id = ids[i]};
        if (i && starting) {
            memset(q.frame[i].data, 0xff, 7);
            q.frame[i].data[7] = 0xfc;
        }
    }
    CHECK(yz_io_queue(&q) && yz_io_poll(true, &m, &fb) == YZ_OK && last_id[0] == 0x200);
    complete(0);
    CHECK(yz_io_poll(true, &m, &fb) == YZ_OK && last_id[0] == 5);
    const unsigned before = sent[0], cancels = aborted[0];
    if (fault != PENDING) {
        complete(0);
        YzFrame f = {.id = 0, .bus = 1, .dlc = 8, .data = {fault == DM_TRIP ? 0x85 : 0x15}};
        CHECK(yz_receive(&m.core, &fb, &f, tick));
        yz_io_feedback(&f);
    }
    YzReason expected = YZ_LINK;
    switch (fault) {
    case DM_TRIP: expected = YZ_DM_FAULT; break;
    case BAD: rx[24] = 1; break;
    case LOST: case PENDING: rx[23] = 12; break;
    case DISABLE: case DOUBLE:
        rx[6] = 0x78; rx[7] = 0x89;
        memcpy(rx + 25, high, 25);
        expected = YZ_INTERLOCK;
        break;
    case STICK: case RECENTRED:
        rx[1] = 0xff;
        memcpy(rx + 25, high, 25);
        expected = YZ_INTERLOCK;
        break;
    case GAP: tick += YZ_RADIO_TIMEOUT_MS; break;
    case LATE: tick += YZ_TICK_MS; expected = YZ_OK; break;
    case ANGLE_GAP: ++fb.encoder[2].epoch; expected = YZ_RX_FAULT; break;
    case OLD_LEG: fb.leg[1].stamp_ms -= YZ_PHASE_MAX_AGE_MS + 1; expected = YZ_RX_FAULT; break;
    }
    if (fault != DM_TRIP && fault != GAP && fault != LATE)
        HAL_UARTEx_RxEventCallback(&huart3, fault == DOUBLE || fault == RECENTRED ? 50 : 25);
    CHECK(yz_io_poll(true, &m, &fb) == expected && sent[0] == before);
    if (fault == LATE) { CHECK(yz_io_busy()); yz_io_cancel(); }
    CHECK(!yz_io_busy());
    if (fault == PENDING) {
        CHECK(aborted[0] == cancels + 1);
        busy[0] = 0;
    }
    /* 无论哪种中断，停车批次仍可发送。 */
    m.stage = YZ_FAULT;
    m.core.state = YZ_IDLE;
    m.last_ms = tick;
    q.serial_master_zero = false;
    for (unsigned i = 1; i < 5; ++i) {
        memset(q.frame[i].data, 0xff, 7);
        q.frame[i].data[7] = 0xfd;
    }
    CHECK(yz_io_queue(&q));
    for (unsigned i = 0; i < 5; ++i) {
        CHECK(yz_io_poll(true, &m, &fb) == YZ_OK && last_id[0] == ids[i]);
        complete(0);
    }
    CHECK(yz_io_poll(false, &m, &fb) == YZ_OK && !yz_io_busy());
}

static void send_test(void)
{
    YzPreview q = {.count = 5};
    for (unsigned i = 0; i < q.count; ++i)
        q.frame[i] = (YzFrame){.bus = i ? 2 : 1, .dlc = 8, .id = 0x100 + i, .data = {i}};
    hcan1.Init.Mode = CAN_MODE_SILENT;
    CHECK(!yz_io_queue(&q) && !yz_io_busy());
    hcan1.Init.Mode = CAN_MODE_NORMAL;
    CHECK(yz_io_queue(&q) && !yz_io_queue(&q));
    CHECK(poll_transport(true) && yz_io_busy() && sent[0] == 1 && sent[1] == 1);
    for (unsigned i = 0; i < 3; ++i) {
        complete(1);
        CHECK(poll_transport(true) && busy[0]);
    }
    CHECK(sent[1] == 4 && yz_io_busy());
    complete(1);
    complete(0);
    CHECK(poll_transport(true) && !yz_io_busy());
    CHECK(yz_io_queue(&q) && poll_transport(true));
    complete(1);
    unsigned before = sent[1];
    CHECK(poll_transport(false) && sent[1] == before && yz_io_busy());
    yz_io_cancel();
    CHECK(aborted[0] == 1 && aborted[1] == 0 && !yz_io_busy());
    unsigned count = sent[0];
    CHECK(yz_io_queue(&q) && poll_transport(true));
    CHECK(sent[0] == count && sent[1] == before + 1);
    busy[0] = 0; /* 异步撤销完成后才可重用此总线。 */
    CHECK(poll_transport(true) && sent[0] == count + 1);
    busy[0] = 0; /* 无 TXOK 的邮箱释放 */
    CHECK(!poll_transport(true));
    yz_io_cancel();
    fail_tx = true;
    CHECK(yz_io_queue(&q) && !poll_transport(true));
    yz_io_cancel();
    CHECK(!yz_io_busy());
}

static void shared_feedback(void)
{
    fail_tx = false;
    YzPreview q = {.count = 5, .serial_master_zero = true};
    const unsigned ids[] = {0x200, 5, 7, 6, 8};
    for (unsigned i = 0; i < 5; ++i)
        q.frame[i] = (YzFrame){.bus = 1, .dlc = 8, .id = ids[i]};
    unsigned before = sent[0], other = sent[1];
    CHECK(yz_io_queue(&q) && poll_transport(true) && last_id[0] == 0x200);
    complete(0);
    for (unsigned n = 1; n <= 4; ++n) {
        CHECK(poll_transport(true) && sent[0] == before + n + 1 && last_id[0] == ids[n]);
        YzFrame reply = {.bus = 1, .id = 0, .dlc = 8, .data = {0x10 + ids[n]}};
        yz_io_feedback(&reply); /* 发送还在途 */
        complete(0);
        if (n & 1) {
            CHECK(poll_transport(true) && !busy[0] && yz_io_busy());
            YzFrame wrong = reply;
            wrong.bus = 2;
            yz_io_feedback(&wrong);
            wrong = reply;
            wrong.id = 0x201;
            yz_io_feedback(&wrong);
            wrong = reply;
            wrong.dlc = 7;
            yz_io_feedback(&wrong);
            wrong = reply;
            wrong.data[0] ^= 1u;
            yz_io_feedback(&wrong);
            CHECK(poll_transport(true) && !busy[0] && yz_io_busy());
        }
        yz_io_feedback(&reply); /* 奇数轮在轮询之后、偶数轮在轮询之前 */
    }
    CHECK(poll_transport(false) && !yz_io_busy() && sent[0] == before + 5 && sent[1] == other);

    /* 等不到 5 号反馈就作废余下旧目标。下一批停车帧无需逐台应答。 */
    CHECK(yz_io_queue(&q) && poll_transport(true));
    complete(0);
    CHECK(poll_transport(true) && last_id[0] == 5);
    complete(0);
    CHECK(poll_transport(false) && yz_io_busy() && !yz_io_queue(&q));
    yz_io_cancel();
    CHECK(!yz_io_busy());
    q.frame[1].dlc = 4;
    CHECK(!yz_io_queue(&q));
    q.frame[1].dlc = 8;
    q.serial_master_zero = false;
    CHECK(yz_io_queue(&q));
    for (unsigned n = 0; n < 5; ++n) {
        CHECK(poll_transport(true) && last_id[0] == ids[n]);
        complete(0);
    }
    CHECK(poll_transport(false) && !yz_io_busy());
}

/* 静态实测只有 8 s 四轮统计，没有逐帧时间戳。用各自首帧和平均周期重建
 * 背景流量，给每帧预留 135 us。回复延迟、16 us 主循环轮询均为合成条件。
 * 直接推进板上同一个发送队列，仲裁按 0、MIT、0x200、四轮的优先级。 */
static void timing(unsigned reply_us, bool should_fit)
{
    const unsigned first[] = {749, 991, 222, 872}, count[] = {8024, 8030, 8042, 8033};
    unsigned next[] = {749, 991, 222, 872}, wheels[4] = {0};
    const unsigned ids[] = {0x200, 5, 7, 6, 8};
    YzPreview q = {.count = 5, .serial_master_zero = true};
    for (unsigned i = 0; i < 5; ++i)
        q.frame[i] = (YzFrame){.bus = 1, .dlc = 8, .id = ids[i]};
    enum { CYCLE = YZ_TICK_MS * 1000, FRAME = 135, END = 8000000 };
    unsigned end = 0, active = 0, reply = 0, due = 0, peak = 0, completed = 0;
    unsigned tx = sent[0];
    for (unsigned now = 0; now <= END; ++now) {
        if (end && now == end) {
            if (active == 0) {
                yz_io_feedback(&(YzFrame){.bus = 1, .dlc = 8, .data = {0x10 + reply}});
                if (reply == 8) {
                    const unsigned took = now - completed * CYCLE;
                    CHECK(took <= CYCLE);
                    if (took > peak) peak = took;
                    ++completed;
                }
                reply = 0;
            } else if (active <= 0x200) {
                complete(0);
                if (active != 0x200) {
                    CHECK(!reply);
                    reply = active;
                    due = now + reply_us;
                }
            }
            end = 0;
        }
        if (now % CYCLE == 0) {
            CHECK(poll_transport(false));
            if (yz_io_busy()) {
                CHECK(!should_fit && !completed);
                yz_io_cancel();
                CHECK(!yz_io_busy());
                printf("CAN1 model: %u us reply delay exceeded %u us, batch cancelled\n", reply_us, CYCLE);
                return;
            }
            if (now == END) break;
            CHECK(yz_io_queue(&q));
        }
        if (!(now % 16)) CHECK(poll_transport(true));
        if (end) continue;
        if (reply && now >= due) active = 0;
        else if (busy[0]) active = last_id[0];
        else {
            unsigned k = 0;
            while (k < 4 && now < next[k]) ++k;
            if (k == 4) continue;
            active = 0x201 + k;
            ++wheels[k];
            next[k] = first[k] + (unsigned)((uint64_t)wheels[k] * END / count[k]);
        }
        end = now + FRAME;
    }
    CHECK(should_fit && completed == END / CYCLE && sent[0] == tx + 5 * completed);
    unsigned frames = 0;
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(wheels[i] <= count[i] && wheels[i] + 2 >= count[i]);
        frames += wheels[i];
    }
    printf("CAN1 model: %u wheel frames, %u cycles, %u us reply delay, max %u/%u us\n",
           frames, completed, reply_us, peak, CYCLE);
}

int main(void)
{
    receive_test();
    send_test();
    shared_feedback();
    for (enum Fault fault = DM_TRIP; fault <= LATE; ++fault) {
        mid_batch(fault, true);
        if (fault != STICK && fault != RECENTRED) mid_batch(fault, false);
    }
    mid_batch(ANGLE_GAP, false);
    mid_batch(OLD_LEG, false);
    puts("20 mid-batch faults/deadlines checked, no stale commands submitted");
    timing(150, true);
    timing(900, false);
    printf("YZ USART3 DMA and bxCAN: %u checks passed\n", checks);
    return 0;
}
#endif
