#include "yz_io.h"
#include "can.h"
#include "dma.h"
#include "usart.h"
#if YZ_FIELD_BOARD
#include "yz_link.h"
#include "yz_record.h"
static YzFieldLink link;
static const YzMotion *field;
static YzFeedback *samples;

bool yz_io_bind_field(const YzMotion *m, YzFeedback *fb)
{
    if (!m || !fb || !m->core.cfg.field.mode || field ||
        SystemCoreClock != YZ_CLOCK_MHZ*1000000u) return false;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    const uint32_t t=DWT->CYCCNT;
    __DSB();
    __ISB();
    if (DWT->CYCCNT==t) return false;
    field=m;
    samples=fb;
    return true;
}

uint32_t yz_io_longest_us(void) { return link.longest_us; }
#endif

#if YZ_DAP_KEYBOARD
#include "yz_keyboard.h"

volatile YzDapMailbox yz_dap;
static YzKeyboard keyboard;
static bool wheels_only = true;

/* 状态字 20..21 位。传统目标使用 SA，专用手动目标只使用 DAP。 */
enum { SA_NO_LINK, SA_RESET_REQUIRED, SA_DOWN, SA_PERMIT };
static unsigned sa;
static uint32_t radio_breaks;

/* 在与 DMA 回调互斥时调用。即使一次 DMA 里先关再开，breaks 仍能锁停。 */
static void sample_keyboard(const YzRadio *radio, uint32_t now)
{
    const uint32_t word = yz_dap.input;
#if YZ_MANUAL_KEYS
    (void)radio;
    sa = SA_PERMIT;
#else
    const bool interrupted = radio_breaks != radio->breaks;
    radio_breaks = radio->breaks;
    if (!radio->valid || now - radio->stamp_ms >= YZ_RADIO_TIMEOUT_MS)
        sa = SA_NO_LINK;
    else if (!yz_radio_neutral(radio))
        sa = SA_RESET_REQUIRED;
    else if (!radio->enabled)
        sa = SA_DOWN;
    else if (interrupted || (sa != SA_DOWN && sa != SA_PERMIT))
        sa = SA_RESET_REQUIRED;
    else
        sa = SA_PERMIT;

    if (sa != SA_PERMIT) {
        /* 不保留关停期间的解锁。恢复后须先收到新关停帧，再按 T。 */
        if (keyboard.rc.valid) yz_radio_offline(&keyboard.rc);
        keyboard.last = word;
        return;
    }
#endif
    yz_keyboard_sample(&keyboard, word, now, wheels_only);
}

/* 第一次成功运行控制周期后才公布签名，未标定的镜像拒绝连接。 */
void yz_io_report(const YzMotion *m)
{
    wheels_only = m->core.cfg.groups == YZ_WHEELS;
    yz_dap.status = yz_keyboard_status(&keyboard, m) | (sa << 20);
    const YzFieldMode mode = m->core.cfg.field.mode;
    yz_dap.magic = mode==YZ_PAIR_FREE ? 0x594b3301u : mode==YZ_PAIR_LOAD ? 0x594b3302u :
                   mode==YZ_PAIR_UP_FIRST ? 0x594b3304u :
                   mode==YZ_STEP_200 ? 0x594b3308u : wheels_only ? 0x594b3204u : 0x594b3208u;
}
#endif
/* ISR 按顺序处理最多两帧，保留中途失控/关门记录。 */
static uint8_t buffer[2 * ET08_FRAME_BYTES + 1];
static volatile bool restart;
#if YZ_STANDALONE_WHEELS || YZ_DAP_KEYBOARD
static volatile YzRadio live = {.flat_only = true};
#else
static volatile YzRadio live;
#endif

static bool receive(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, buffer, sizeof buffer) != HAL_OK) return false;
    __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
    return true;
}

bool yz_io_init(void)
{
#if YZ_DAP_KEYBOARD
    keyboard = (YzKeyboard){0};
    yz_dap = (YzDapMailbox){0};
    live = (YzRadio){.flat_only = true};
    sa = SA_NO_LINK;
    radio_breaks = 0;
    wheels_only = true;
#endif
#if YZ_MANUAL_KEYS
    /* 此目标没有遥控接收机依赖，输入超时由键鼠帧的时间戳判定。 */
    return true;
#else
    MX_DMA_Init();
    MX_USART3_UART_Init();
    /* PC11，RF206S 100000 8E2。F4 的字长包含校验位。 */
    huart3.Init.BaudRate = 100000;
    huart3.Init.WordLength = UART_WORDLENGTH_9B;
    huart3.Init.StopBits = UART_STOPBITS_2;
    huart3.Init.Parity = UART_PARITY_EVEN;
    huart3.Init.Mode = UART_MODE_RX;
    return HAL_UART_Init(&huart3) == HAL_OK && receive();
#endif
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    if (uart != &huart3 || HAL_UARTEx_GetRxEventType(uart) == HAL_UART_RXEVENT_HT) return;
    YzRadio rc = live;
    if (!size || size > sizeof buffer || size % ET08_FRAME_BYTES) {
        ++rc.bad;
        yz_radio_offline(&rc);
    } else {
        for (unsigned i = 0; i < size; i += ET08_FRAME_BYTES) {
#if YZ_DAP_KEYBOARD
            const uint32_t lost = rc.lost;
#endif
            yz_radio_feed(&rc, buffer + i, ET08_FRAME_BYTES, HAL_GetTick());
#if YZ_DAP_KEYBOARD
            /* SA 是键鼠版的停机输入，丢帧不沿用上一帧的许可。 */
            if (rc.lost != lost) yz_radio_offline(&rc);
#endif
        }
    }
    restart = !receive();
    if (restart) yz_radio_offline(&rc);
    live = rc;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart3) return;
    YzRadio rc = live;
    yz_radio_offline(&rc);
    ++rc.bad;
    live = rc;
    restart = true;
}

void yz_io_read(YzRadio *rc)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (restart && huart3.RxState == HAL_UART_STATE_READY &&
        huart3.hdmarx->State == HAL_DMA_STATE_READY) restart = !receive();
#if YZ_DAP_KEYBOARD
    const YzRadio radio = live;
    sample_keyboard(&radio, HAL_GetTick());
    *rc = keyboard.rc;
#else
    *rc = live;
#endif
    __set_PRIMASK(mask);
}

/* 两个 bxCAN 独立推进，每路最多一个在途邮箱。主循环轮询完成标志，
 * 另一条总线无需等待。一个周期未发完就撤销，不在后续周期补发旧目标。 */
static CAN_HandleTypeDef *const bus[2] = {&hcan1, &hcan2};
static uint32_t pending[2], aborting[2], unsent;
static uint8_t awaiting[2];
static YzPreview queued;

bool yz_io_busy(void)
{
#if YZ_FIELD_BOARD
    if (field) return link.phase!=YZ_LINK_IDLE || pending[0] || aborting[0];
#endif
    return unsent || pending[0] || pending[1] || awaiting[0] || awaiting[1];
}

void yz_io_cancel(void)
{
#if YZ_FIELD_BOARD
    if (field) link.phase=YZ_LINK_IDLE;
#endif
    unsent = 0;
    for (unsigned i = 0; i < 2; ++i) {
        awaiting[i] = 0;
        if (pending[i] && HAL_CAN_IsTxMessagePending(bus[i], pending[i])) {
            /* ABRQ 只申请撤销，邮箱未释放时不可追加本总线的下一批。 */
            aborting[i] = pending[i];
            HAL_CAN_AbortTxRequest(bus[i], pending[i]);
        }
        pending[i] = 0;
    }
}

bool yz_io_queue(const YzPreview *batch)
{
#if YZ_FIELD_BOARD
    if (field) {
        if (!batch || yz_io_busy() || hcan1.Init.Mode!=CAN_MODE_NORMAL) return false;
        if (!batch->count) return yz_field_batch(field)==YZ_BATCH_NONE;
        samples->receipt=(YzReceipt){0};
        if (yz_field_batch(field)==YZ_BATCH_DISABLE) samples->fd_replies=0;
        if (field->stage==YZ_PREFLIGHT && !field->field.check_step) link.longest_us=0;
        return yz_link_begin(&link,field,samples,batch,DWT->CYCCNT);
    }
#endif
    if (!batch || !batch->count || batch->count > sizeof queued.frame / sizeof *queued.frame ||
        yz_io_busy()) return false;
#if YZ_STANDALONE_WHEELS
    /* 在实际发送边界再次限制地址、类型和每路电流，任何达妙命令都不能入队。 */
    const YzFrame *wheel = &batch->frame[0];
    if (batch->count != 1 || batch->serial_master_zero || wheel->bus != 1 ||
        wheel->id != 0x200 || wheel->dlc != 8) return false;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const int word = wheel->data[2*i] * 256 + wheel->data[2*i + 1];
        const int value = word < 32768 ? word : word - 65536;
        if (value < -YZ_CURRENT_MAX || value > YZ_CURRENT_MAX) return false;
    }
#endif
    for (unsigned j = 0; j < batch->count; ++j) {
        const YzFrame *f = &batch->frame[j];
        if (f->bus < 1 || f->bus > 2 || f->dlc > 8 || f->id > 0x7ff ||
            bus[f->bus - 1]->Init.Mode != CAN_MODE_NORMAL) return false;
        if (batch->serial_master_zero && (f->dlc != 8 || !f->id ||
            (f->id > 15 && f->id != 0x200 && f->id != 0x1ff))) return false;
    }
    queued = *batch;
    unsent = (1u << batch->count) - 1;
    return true;
}

static bool sent_ok(unsigned i)
{
    const uint32_t mask = pending[i] == CAN_TX_MAILBOX0 ? CAN_TSR_TXOK0 :
                          pending[i] == CAN_TX_MAILBOX1 ? CAN_TSR_TXOK1 : CAN_TSR_TXOK2;
    return (bus[i]->Instance->TSR & mask) != 0;
}

#if YZ_FIELD_BOARD
/* RX 在写入反馈之前核实事务。没有事务时不采信任何主动上报。 */
YzReason yz_io_dm_reply(const YzFrame *f, uint32_t now)
{
    if (!field || (!field->field.engaged && field->stage!=YZ_PREFLIGHT)) return YZ_OK;
    const uint32_t counter=DWT->CYCCNT;
    YzReason reason=yz_link_reply(&link,&field->core,samples,f,now,counter);
    if (reason==YZ_OK && link.request.kind!=YZ_BATCH_REG) yz_record_leg(f,counter);
    /* 同号迟到帧不能确认本轮停机，也不能饿死其余轴的失能发送。 */
    if (field->field.closing && reason!=YZ_OK) {
        return YZ_OK;
    }
    return reason;
}

static bool field_tx(bool allow_new, uint32_t now)
{
    CAN_HandleTypeDef *can=&hcan1;
    if (!(DWT->CTRL&DWT_CTRL_CYCCNTENA_Msk)) return false;
    if (aborting[0]) {
        if (HAL_CAN_IsTxMessagePending(can,aborting[0])) {
            /* 已请求撤销的邮箱仍占用硬件。禁止再提交另一份命令。 */
            return HAL_CAN_AbortTxRequest(can,aborting[0])==HAL_OK;
        }
        aborting[0]=0;
    }
    if (yz_link_expired(&link,now,DWT->CYCCNT)) return false;
    if (pending[0]) {
        if (HAL_CAN_IsTxMessagePending(can,pending[0])) return true;
        const unsigned shift=pending[0]==CAN_TX_MAILBOX0 ? 0 : pending[0]==CAN_TX_MAILBOX1 ? 8 : 16;
        const unsigned result=(can->Instance->TSR>>shift)&15u;
        pending[0]=0;
        if (result!=3) return yz_link_arbitration(&link,result,DWT->CYCCNT);
        if (!yz_link_tx_ok(&link,DWT->CYCCNT)) return false;
    }
    yz_link_progress_stop(&link,DWT->CYCCNT);
    if (!allow_new || link.phase!=YZ_LINK_NEXT) return true;
    if (HAL_CAN_GetRxFifoFillLevel(can,CAN_RX_FIFO0) ||
        HAL_CAN_GetTxMailboxesFreeLevel(can)!=3) return true;
    const YzFrame *f=yz_link_submit(&link,DWT->CYCCNT);
    if (!f || f->bus!=1) return false;
    CAN_TxHeaderTypeDef h={.StdId=f->id,.RTR=CAN_RTR_DATA,.IDE=CAN_ID_STD,.DLC=f->dlc};
    /* 仅本模块拥有邮箱，清掉旧完成位，启用 NART 禁止硬件重放。 */
    if (!(can->Instance->MCR&CAN_MCR_NART)) return false;
    can->Instance->TSR=CAN_TSR_RQCP0|CAN_TSR_RQCP1|CAN_TSR_RQCP2;
    return HAL_CAN_AddTxMessage(can,&h,f->data,&pending[0])==HAL_OK;
}
#endif

/* 仅主循环调用。接收可能先于发送完成轮询，因此也在这里核对邮箱状态。
 * 对同一总线，前一台的应答到达后才允许下一条 MIT 命令进入邮箱。 */
void yz_io_feedback(const YzFrame *f)
{
    if (!f || f->bus < 1 || f->bus > 2 || f->id || f->dlc != 8) return;
    const unsigned i = f->bus - 1;
    if (!awaiting[i] || (f->data[0] & 15u) != awaiting[i]) return;
    if (pending[i] && (HAL_CAN_IsTxMessagePending(bus[i], pending[i]) || !sent_ok(i))) return;
    awaiting[i] = 0;
}

static bool poll_tx(bool allow_new_tx)
{
    for (unsigned i = 0; i < 2; ++i) {
        CAN_HandleTypeDef *can = bus[i];
        if (aborting[i]) {
            if (HAL_CAN_IsTxMessagePending(can, aborting[i])) continue;
            aborting[i] = 0;
        }
        if (pending[i]) {
            if (HAL_CAN_IsTxMessagePending(can, pending[i])) continue;
            const bool ok = sent_ok(i);
            pending[i] = 0;
            if (!ok) return false;
        }
        if (!allow_new_tx || awaiting[i]) continue;
        for (unsigned j = 0; unsent && j < queued.count; ++j) {
            const YzFrame *f = &queued.frame[j];
            if (!(unsent & (1u << j)) || f->bus != i + 1) continue;
            if (!HAL_CAN_GetTxMailboxesFreeLevel(can)) break;
            CAN_TxHeaderTypeDef header = {.StdId = f->id, .RTR = CAN_RTR_DATA,
                                        .IDE = CAN_ID_STD, .DLC = f->dlc};
            if (HAL_CAN_AddTxMessage(can, &header, f->data, &pending[i]) != HAL_OK) return false;
            if (queued.serial_master_zero && f->id <= 15) awaiting[i] = (uint8_t)f->id;
            unsent &= ~(1u << j);
            break;
        }
    }
    return true;
}

static YzReason check_command(const YzMotion *m, const YzFeedback *fb, uint32_t now)
{
    /* 失能和零电流帧在失联后仍要发。 */
    if (m->field.closing) return YZ_OK;
    const bool startup=m->stage==YZ_STARTING || m->stage==YZ_PREFLIGHT || m->stage==YZ_REFRESH;
    if (!startup && m->core.state != YZ_RUNNING) return YZ_OK;
    const bool strict=m->core.cfg.field.mode!=YZ_FIELD_NONE;
    if ((strict || m->core.cfg.wheel_current_only) && fb->wheel_trip) return YZ_RX_FAULT;
    if ((strict || m->core.cfg.groups == YZ_ALL) && fb->dm_trip) return YZ_DM_FAULT;
    if (strict) {
        for (unsigned i=0;i<4;++i) {
            if (!fb->wheel[i].valid || fb->wheel[i].fault || !fb->encoder[i].valid ||
                now-fb->wheel[i].stamp_ms>YZ_TICK_MS) return YZ_RX_FAULT;
        }
    }
    /* 批次是逐个邮箱提交的。中途出现断档时，不把计算时的旧命令继续发完。
     * 启动阶段尚未收到使能后的反馈，停机批次亦不得被此检查挡住。 */
    if (m->core.cfg.loops.enabled && m->core.state == YZ_RUNNING &&
        !yz_pair(m->core.cfg.field.mode)) {
        for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
            if (!fb->encoder[i].valid || fb->encoder[i].epoch != m->core.wheel_axis[i].epoch ||
                now - fb->wheel[i].stamp_ms > YZ_PHASE_MAX_AGE_MS) return YZ_RX_FAULT;
        }
        if (m->core.cfg.groups == YZ_ALL) {
            for (unsigned i = 0; i < YZ_SIDES; ++i)
                if (now - fb->track[i].stamp_ms > YZ_PHASE_MAX_AGE_MS ||
                    now - fb->leg[i].stamp_ms > YZ_PHASE_MAX_AGE_MS) return YZ_RX_FAULT;
        }
    }
#if YZ_DAP_KEYBOARD
    const YzRadio radio = live;
    sample_keyboard(&radio, now);
    const YzRadio r = keyboard.rc;
#else
    const YzRadio r = live;
#endif
    if (!r.valid || now - r.stamp_ms >= YZ_RADIO_TIMEOUT_MS) return YZ_LINK;
    /* 新鲜的主动关停立即撤销邮箱。控制拍读取同一关停输入，转入失能核验。
     * 同一拍内重新解锁会因 breaks 改变而锁停。 */
    if (strict && !r.enabled && yz_radio_neutral(&r)) {
        yz_io_cancel();
        return YZ_OK;
    }
    if (!r.enabled || r.breaks != m->breaks || r.mode != m->mode ||
        (m->mode == YZ_UP && r.height != m->height) ||
        (strict && (r.lost != m->lost || r.stick_events != m->stick_events)) ||
        (startup && (!yz_radio_neutral(&r) ||
         m->stick_events != r.stick_events || m->pauses != r.pauses))) return YZ_INTERLOCK;
    return YZ_OK;
}

YzReason yz_io_poll(bool allow_new_tx, const YzMotion *m, const YzFeedback *fb)
{
    /* USART 回调不能插在检查与提交之间。这里不等待应答或邮箱释放。 */
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    YzReason why = m && fb ? check_command(m, fb, now) : YZ_INTERLOCK;
#if YZ_FIELD_BOARD
    if (field) {
        if (why==YZ_OK && !field_tx(allow_new_tx,now)) why=YZ_TRANSPORT;
    } else
#endif
    if (why == YZ_OK && !poll_tx(allow_new_tx && now - m->last_ms < YZ_TICK_MS))
        why = YZ_TRANSPORT;
    if (why != YZ_OK) yz_io_cancel();
    __set_PRIMASK(mask);
    return why;
}
