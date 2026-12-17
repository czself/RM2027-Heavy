#include "yz_io.h"
#include "can.h"
#include "dma.h"
#include "usart.h"

/* 独立镜像只接 ET08。ISR 按顺序处理最多两帧，保留中途失控/关门记录。 */
static uint8_t buffer[2 * ET08_FRAME_BYTES + 1];
static volatile bool restart;
#if YZ_STANDALONE_WHEELS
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
    MX_DMA_Init();
    MX_USART3_UART_Init();
    /* PC11，RF206S 100000 8E2。F4 的字长包含校验位。 */
    huart3.Init.BaudRate = 100000;
    huart3.Init.WordLength = UART_WORDLENGTH_9B;
    huart3.Init.StopBits = UART_STOPBITS_2;
    huart3.Init.Parity = UART_PARITY_EVEN;
    huart3.Init.Mode = UART_MODE_RX;
    return HAL_UART_Init(&huart3) == HAL_OK && receive();
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    if (uart != &huart3 || HAL_UARTEx_GetRxEventType(uart) == HAL_UART_RXEVENT_HT) return;
    YzRadio rc = live;
    if (!size || size > sizeof buffer || size % ET08_FRAME_BYTES) {
        ++rc.bad;
        yz_radio_offline(&rc);
    } else {
        for (unsigned i = 0; i < size; i += ET08_FRAME_BYTES)
            yz_radio_feed(&rc, buffer + i, ET08_FRAME_BYTES, HAL_GetTick());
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
    *rc = live;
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
    return unsent || pending[0] || pending[1] || awaiting[0] || awaiting[1];
}

void yz_io_cancel(void)
{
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
    if (m->stage != YZ_STARTING && m->core.state != YZ_RUNNING) return YZ_OK;
    if (m->core.cfg.wheel_current_only && fb->wheel_trip) return YZ_RX_FAULT;
    if (m->core.cfg.groups == YZ_ALL && fb->dm_trip) return YZ_DM_FAULT;
    /* 批次是逐个邮箱提交的。中途出现断档时，不把计算时的旧命令继续发完。
     * 启动阶段尚未收到使能后的反馈，停机批次亦不得被此检查挡住。 */
    if (m->core.cfg.loops.enabled && m->core.state == YZ_RUNNING) {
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
    const YzRadio r = live;
    if (!r.valid || now - r.stamp_ms >= YZ_RADIO_TIMEOUT_MS) return YZ_LINK;
    if (!r.enabled || r.breaks != m->breaks || r.mode != m->mode ||
        (m->mode == YZ_UP && r.height != m->height) ||
        (m->stage == YZ_STARTING && (!yz_radio_neutral(&r) ||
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
    if (why == YZ_OK && !poll_tx(allow_new_tx && now - m->last_ms < YZ_TICK_MS))
        why = YZ_TRANSPORT;
    if (why != YZ_OK) yz_io_cancel();
    __set_PRIMASK(mask);
    return why;
}
