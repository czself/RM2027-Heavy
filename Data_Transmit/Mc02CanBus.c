#include "Mc02CanBus.h"
#include <string.h>

#define MC02_BUS_CAN1 MC02_CAN_BUS1  /*!< FDCAN1 逻辑总线号的模块内别名。 */
#define MC02_BUS_CAN2 MC02_CAN_BUS2  /*!< FDCAN2 逻辑总线号的模块内别名。 */
#define MC02_BUS_CAN3 MC02_CAN_BUS3  /*!< FDCAN3 逻辑总线号的模块内别名。 */
#define MC02_CPU_MHZ 480u  /*!< 当前内核频率，MHz，DWT 每微秒计数 480 次。 */
#define MC02_SRAMCAN_WORDS 2560u  /*!< 三路 FDCAN 共用消息 RAM 容量，单位为 32 位字。 */

volatile Mc02CanStats g_mc02_can_stats;

typedef struct {
    Mc02CanFrame q[MC02_CAN_RXQ_SIZE];
    volatile uint16_t head, tail; /* ISR 推进 head 写入；板级任务在临界区内推进 tail 读出。 */
} Mc02RxQueue;

static Mc02RxQueue rxq[3];
static FDCAN_HandleTypeDef *hdl[3];
static uint8_t tx_marker_seq[3];
static Mc02CanTxRequest *active_req[3];
static uint8_t active_marker[3];
static volatile bool inited;

/* 64 位连续微秒时基：DWT CYCCNT@480MHz 32 位约 8.95 s 回绕，
 * 用软件累加扩展；所有访问在关中断区内完成，板级任务/ISR 共用安全。 */
static uint32_t time_last_cyc;
static uint32_t time_rem; /* 上次换算剩余的内核周期数，范围为 0 至 479。 */
static uint64_t time_us_acc;

/**
 * @brief 用无符号差处理 DWT 的单次回绕，将整微秒和不足一微秒的周期余数分别累计。调用者已屏蔽中断。
 */
static uint64_t time_update_locked(void)
{
    const uint32_t cyc = DWT->CYCCNT;
    const uint32_t delta = cyc - time_last_cyc;
    time_last_cyc = cyc;
    time_us_acc += (uint64_t)(delta / MC02_CPU_MHZ);
    time_rem += delta % MC02_CPU_MHZ;
    if (time_rem >= MC02_CPU_MHZ) {
        time_rem -= MC02_CPU_MHZ;
        ++time_us_acc;
    }
    return time_us_acc;
}

/**
 * @brief 保存 PRIMASK 后更新共享时基，恢复进入函数前的中断状态，避免 ISR 与板级任务同时累加。
 */
uint64_t Mc02Can_TimeUs64(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint64_t us = time_update_locked();
    __set_PRIMASK(primask);
    return us;
}

/**
 * @brief 复用同一个累计时基，只返回其低 32 位。
 */
uint32_t Mc02Can_Micros(void)
{
    return (uint32_t)Mc02Can_TimeUs64();
}

/**
 * @brief 把 HAL 帧头中的 DLC 编码转换为字节数。未知或超出经典 CAN 长度时返回 0xff，交由接收层拒收。
 */
static uint32_t dlc_to_bytes(uint32_t dlc)
{
    switch (dlc) {
    case FDCAN_DLC_BYTES_0: return 0;
    case FDCAN_DLC_BYTES_1: return 1;
    case FDCAN_DLC_BYTES_2: return 2;
    case FDCAN_DLC_BYTES_3: return 3;
    case FDCAN_DLC_BYTES_4: return 4;
    case FDCAN_DLC_BYTES_5: return 5;
    case FDCAN_DLC_BYTES_6: return 6;
    case FDCAN_DLC_BYTES_7: return 7;
    case FDCAN_DLC_BYTES_8: return 8;
    default: return 0xffu;
    }
}

/**
 * @brief 将已绑定的 HAL 句柄映射到数组下标 0 至 2，外来句柄返回 -1。
 */
static int bus_index_from_handle(const FDCAN_HandleTypeDef *h)
{
    for (unsigned i = 0; i < 3u; ++i)
        if (hdl[i] == h) return (int)i;
    return -1;
}

/**
 * @brief 在对应总线上累计拒收并保存最近一帧的 ID、载荷、拒收原因和读取时刻，供诊断定位。
 */
static void record_rejected(unsigned bi, uint16_t id, uint8_t dlc, const uint8_t data[8],
                            uint8_t verdict, uint64_t us)
{
    g_mc02_can_stats.rx_rejected[bi]++;
    g_mc02_can_stats.last_rejected_id[bi] = id;
    g_mc02_can_stats.last_rejected_dlc[bi] = dlc;
    if (data) memcpy((void *)g_mc02_can_stats.last_rejected_data[bi], data, 8);
    g_mc02_can_stats.last_rejected_verdict[bi] = verdict;
    g_mc02_can_stats.last_rejected_us[bi] = us;
}

/**
 * @brief 将已通过校验的帧写入该总线的软件队列，保留一个空槽区分空与满。满时丢弃新帧并增加丢帧计数。
 */
static void push_rx(unsigned bi, uint16_t id, uint8_t dlc, const uint8_t data[8],
                    uint64_t us)
{
    Mc02RxQueue *q = &rxq[bi];
    const uint16_t head = q->head;
    const uint16_t next = (uint16_t)((head + 1u) % MC02_CAN_RXQ_SIZE);
    if (next == q->tail) {
        g_mc02_can_stats.rx_queue_drops[bi]++;
        return;
    }
    Mc02CanFrame *f = &q->q[head];
    memset(f, 0, sizeof *f);
    f->bus = (uint8_t)(bi + 1u);
    f->id = id;
    f->dlc = dlc;
    memcpy(f->data, data, dlc > 8u ? 8u : dlc);
    f->rx_us = us;
    q->head = next;
    __DMB();
    const unsigned depth = (unsigned)((next + MC02_CAN_RXQ_SIZE - q->tail) % MC02_CAN_RXQ_SIZE);
    if (depth > g_mc02_can_stats.rx_queue_peak[bi])
        g_mc02_can_stats.rx_queue_peak[bi] = depth;
    g_mc02_can_stats.rx_accepted[bi]++;
}

/**
 * @brief 每次最多读取16帧，在硬件出队时取DWT时标。CAN1/2由ISR调用，CAN3由板级轮询调用。
 * @param[in] bi 已绑定的总线下标，0=CAN1、1=CAN2、2=CAN3；检查帧格式和路由后进入同一软件队列。
 */
static void drain_rx_hw(unsigned bi)
{
    FDCAN_HandleTypeDef *h = hdl[bi];
    if (!h) return;
    for (unsigned n = 0; n < 16u; ++n) {
        if (HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0) == 0u) break;
        FDCAN_RxHeaderTypeDef hdr;
        uint8_t data[8] = {0};
        if (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &hdr, data) != HAL_OK) break;
        const uint64_t us = Mc02Can_TimeUs64();
        const uint8_t bus = (uint8_t)(bi + 1u);
        g_mc02_can_stats.rx_frames[bi]++;
        g_mc02_can_stats.last_rx_us[bi] = us;
        const bool classic_std = (hdr.IdType == FDCAN_STANDARD_ID &&
                                  hdr.RxFrameType == FDCAN_DATA_FRAME &&
                                  hdr.FDFormat == FDCAN_CLASSIC_CAN);
        const uint32_t bytes = dlc_to_bytes(hdr.DataLength);
        if (!classic_std || bytes > 8u) {
            g_mc02_can_stats.bad_frames[bi]++;
            record_rejected(bi, (uint16_t)hdr.Identifier, (uint8_t)(bytes > 8u ? 8u : bytes),
                            data, MC02_CAN_REJECT_FRAME_TYPE, us);
            continue;
        }
        const Mc02CanVerdict v = Mc02Can_CheckRx(bus, (uint16_t)hdr.Identifier,
                                                 (uint8_t)bytes, data, true);
        if (v != MC02_CAN_OK) {
            record_rejected(bi, (uint16_t)hdr.Identifier, (uint8_t)bytes, data, (uint8_t)v, us);
            continue;
        }
        push_rx(bi, (uint16_t)hdr.Identifier, (uint8_t)bytes, data, us);
    }
}

/**
 * @brief 处理本总线 TX Event 并核对 MessageMarker，匹配成功才结束当前请求。等待超过 3000 µs 时清理在途状态并记录超时。
 */
static void poll_tx_events(unsigned bi)
{
    FDCAN_HandleTypeDef *h = hdl[bi];
    if (!h) return;
    if (__HAL_FDCAN_GET_FLAG(h, FDCAN_FLAG_TX_EVT_FIFO_ELT_LOST)) {
        __HAL_FDCAN_CLEAR_FLAG(h, FDCAN_FLAG_TX_EVT_FIFO_ELT_LOST);
        g_mc02_can_stats.tx_event_lost[bi]++;
    }
    FDCAN_TxEventFifoTypeDef ev;
    while (HAL_FDCAN_GetTxEvent(h, &ev) == HAL_OK) {
        const uint8_t marker = (uint8_t)ev.MessageMarker;
        if (active_req[bi] && marker == active_marker[bi]) {
            Mc02CanTxRequest *r = active_req[bi];
            /* H7 Tx Event 成功事件可能给出 FDCAN_TX_EVENT(0x400000) 或
             * FDCAN_TX_IN_SPITE_OF_ABORT(0x800000) 编码（实测成功发送为 0x800000）；
             * 两者都表示帧已真实上总线，任一置位即 TXOK。 */
            const bool tx_ok =
                (ev.EventType & (FDCAN_TX_EVENT | FDCAN_TX_IN_SPITE_OF_ABORT)) != 0u;
            r->Flags = tx_ok ? FDCAN_TX_EVENT : 0u;
            r->Pending = 0u;
            r->DoneUs = Mc02Can_TimeUs64();
            active_req[bi] = NULL;
            g_mc02_can_stats.last_tx_done_us[bi] = r->DoneUs;
            g_mc02_can_stats.last_tx_event_type[bi] = ev.EventType;
            if (g_mc02_can_stats.tx_pending[bi]) g_mc02_can_stats.tx_pending[bi]--;
            if (tx_ok) g_mc02_can_stats.tx_completed[bi]++;
            else g_mc02_can_stats.tx_failed[bi]++;
        }
    }
    /* 软件超时保护：总线无 ACK/仲裁失败时避免在途请求永久占用 */
    if (active_req[bi]) {
        Mc02CanTxRequest *r = active_req[bi];
        const uint64_t now = Mc02Can_TimeUs64();
        if (now - r->SubmitUs > MC02_CAN_TX_TIMEOUT_US) {
            (void)HAL_FDCAN_AbortTxRequest(h, 0xFFu);
            r->Flags = 0u;
            r->Pending = 0u;
            r->DoneUs = now;
            active_req[bi] = NULL;
            if (g_mc02_can_stats.tx_pending[bi]) g_mc02_can_stats.tx_pending[bi]--;
            g_mc02_can_stats.tx_timeouts[bi]++;
            g_mc02_can_stats.tx_failed[bi]++;
        }
    }
}

/**
 * @brief 记录 FIFO0 硬件丢帧标志，并从 PSR 刷新当前 Bus Off、Error Passive 和 Error Warning 状态。
 */
static void poll_errors(unsigned bi)
{
    FDCAN_HandleTypeDef *h = hdl[bi];
    if (!h) return;
    if (__HAL_FDCAN_GET_FLAG(h, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST)) {
        __HAL_FDCAN_CLEAR_FLAG(h, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
        g_mc02_can_stats.rx_fifo_lost[bi]++;
    }
    const uint32_t psr = h->Instance->PSR;
    g_mc02_can_stats.bus_off[bi] = (psr & FDCAN_PSR_BO) ? 1u : 0u;
    g_mc02_can_stats.error_passive_active[bi] = (psr & FDCAN_PSR_EP) ? 1u : 0u;
    g_mc02_can_stats.error_warning_active[bi] = (psr & FDCAN_PSR_EW) ? 1u : 0u;
}

/**
 * @brief 把 HAL 实际地址转换为相对 SRAMCAN_BASE 的 32 位字偏移，以左闭右开区间逐对检查。
 */
bool Mc02Can_MessageRamLayoutOk(void)
{
    /* 每个 FDCAN 实例实际占用 [MessageRAMOffset, EndAddress) 字，区间不得重叠/越界 */
    for (unsigned i = 0; i < 3u; ++i) {
        const FDCAN_HandleTypeDef *h = hdl[i];
        if (!h) return false;
        const uint32_t start = (h->msgRam.StandardFilterSA - SRAMCAN_BASE) / 4u;
        const uint32_t end = (h->msgRam.EndAddress - SRAMCAN_BASE) / 4u;
        if (end > MC02_SRAMCAN_WORDS || start >= end) return false;
        for (unsigned j = 0; j < i; ++j) {
            const FDCAN_HandleTypeDef *o = hdl[j];
            const uint32_t os = (o->msgRam.StandardFilterSA - SRAMCAN_BASE) / 4u;
            const uint32_t oe = (o->msgRam.EndAddress - SRAMCAN_BASE) / 4u;
            if (start < oe && os < end) return false;
        }
    }
    return true;
}

/**
 * @brief 先屏蔽中断，防止清零期间 ISR 写计数。恢复 PRIMASK 后按新起点继续累计。
 */
void Mc02Can_ResetStats(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memset((void *)&g_mc02_can_stats, 0, sizeof g_mc02_can_stats);
    __set_PRIMASK(primask);
}

/**
 * @brief 重置队列和时基后依次配置、启动三路总线。在最后的 RAM 检查通过后才置初始化标志，途中失败立即返回。
 */
HAL_StatusTypeDef Mc02Can_Init(FDCAN_HandleTypeDef *can1, FDCAN_HandleTypeDef *can2,
                               FDCAN_HandleTypeDef *can3)
{
    if (!can1 || !can2 || !can3) return HAL_ERROR;
    memset((void *)&g_mc02_can_stats, 0, sizeof g_mc02_can_stats);
    memset((void *)rxq, 0, sizeof rxq);
    memset(active_req, 0, sizeof active_req);
    memset(active_marker, 0, sizeof active_marker);
    memset(tx_marker_seq, 0, sizeof tx_marker_seq);
    hdl[0] = can1; hdl[1] = can2; hdl[2] = can3;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __DSB();
    __ISB();
    time_last_cyc = 0u;
    time_rem = 0u;
    time_us_acc = 0u;

    FDCAN_HandleTypeDef *const all[3] = {can1, can2, can3};
    for (unsigned i = 0; i < 3u; ++i) {
        FDCAN_HandleTypeDef *h = all[i];
        if (HAL_FDCAN_ConfigGlobalFilter(h, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT,
                                         FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
            return HAL_ERROR;
        if (HAL_FDCAN_Start(h) != HAL_OK) return HAL_ERROR;
        /* 沿用交接包修复：CAN3由任务轮询接收，避开已知FDCAN3中断卡住路径。
         * CAN1/2保留接收与错误中断，三路TX完成仍由Event FIFO轮询。 */
        if (i < 2u && HAL_FDCAN_ActivateNotification(
                h, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                   FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ERROR_WARNING,
                0u) != HAL_OK)
            return HAL_ERROR;
    }
    if (!Mc02Can_MessageRamLayoutOk()) return HAL_ERROR;
    inited = true;
    return HAL_OK;
}

/**
 * @brief 先更新上笔请求，再做本帧路由检查。只有硬件入队成功才登记请求地址、标记和提交时刻。
 */
HAL_StatusTypeDef Mc02Can_SendRequest(uint8_t bus, uint16_t id, uint8_t dlc,
                                      const uint8_t data[8], Mc02CanTxRequest *request)
{
    if (!inited || bus < 1u || bus > 3u || !hdl[bus - 1] || !data || !request)
        return HAL_ERROR;
    const unsigned bi = bus - 1u;
    Mc02Can_TxPoll();
    if (dlc > 8u) return HAL_ERROR;
    const Mc02CanVerdict v = Mc02Can_CheckTx(bus, id, dlc, data);
    g_mc02_can_stats.tx_requests[bi]++;
    if (v != MC02_CAN_OK) {
        g_mc02_can_stats.tx_rejected[bi]++;
        return HAL_ERROR;
    }
    if (active_req[bi] != NULL) {
        g_mc02_can_stats.tx_busy[bi]++;
        return HAL_BUSY;
    }
    FDCAN_TxHeaderTypeDef th;
    memset(&th, 0, sizeof th);
    th.Identifier = id;
    th.IdType = FDCAN_STANDARD_ID;
    th.TxFrameType = FDCAN_DATA_FRAME;
    th.DataLength = (dlc == 0u) ? FDCAN_DLC_BYTES_0 : (dlc == 1u) ? FDCAN_DLC_BYTES_1 :
                    (dlc == 2u) ? FDCAN_DLC_BYTES_2 : (dlc == 3u) ? FDCAN_DLC_BYTES_3 :
                    (dlc == 4u) ? FDCAN_DLC_BYTES_4 : (dlc == 5u) ? FDCAN_DLC_BYTES_5 :
                    (dlc == 6u) ? FDCAN_DLC_BYTES_6 : (dlc == 7u) ? FDCAN_DLC_BYTES_7 : FDCAN_DLC_BYTES_8;
    th.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    th.BitRateSwitch = FDCAN_BRS_OFF;
    th.FDFormat = FDCAN_CLASSIC_CAN;
    th.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;
    const uint8_t marker = (uint8_t)(tx_marker_seq[bi] + 1u);
    th.MessageMarker = marker;
    if (HAL_FDCAN_AddMessageToTxFifoQ(hdl[bi], &th, (uint8_t *)data) != HAL_OK) {
        g_mc02_can_stats.tx_failed[bi]++;
        return HAL_ERROR;
    }
    tx_marker_seq[bi] = marker;
    request->Flags = 0u;
    request->Pending = 1u;
    request->Bus = bus;
    request->SubmitUs = Mc02Can_TimeUs64();
    request->DoneUs = 0u;
    /* 保存对象地址供后续轮询回写，调用者须让它存活到 Pending 清零。 */
    active_req[bi] = request;
    active_marker[bi] = marker;
    g_mc02_can_stats.tx_accepted[bi]++;
    g_mc02_can_stats.tx_pending[bi]++;
    return HAL_OK;
}

/**
 * @brief 每路复用一个静态请求对象，把驱动的提交结果转换为布尔值。
 */
bool Mc02Can_Send(uint8_t bus, uint16_t id, uint8_t dlc, const uint8_t data[8])
{
    static Mc02CanTxRequest internal_req[3];
    if (bus < 1u || bus > 3u) return false;
    return Mc02Can_SendRequest(bus, id, dlc, data, &internal_req[bus - 1u]) == HAL_OK;
}

/**
 * @brief 按请求对象地址找到总线，向硬件申请中止；后续事件或超时路径决定 Pending 与 Flags。
 */
void Mc02Can_Abort(Mc02CanTxRequest *request)
{
    if (!request || !request->Pending) return;
    for (unsigned b = 0; b < 3u; ++b) {
        if (active_req[b] == request) {
            (void)HAL_FDCAN_AbortTxRequest(hdl[b], 0xFFu); /* bitmask Tx FIFO 元素 */
            break;
        }
    }
}

/**
 * @brief 在板级任务扫描全部三路，收取硬件发送结果并刷新错误状态。尚未初始化时跳过。
 */
void Mc02Can_TxPoll(void)
{
    if (!inited) return;
    for (unsigned b = 0; b < 3u; ++b) {
        poll_tx_events(b);
        poll_errors(b);
    }
}

/**
 * @brief 板级任务延续64位时基、处理三路发送与错误状态，再从CAN3 FIFO0最多搬运16帧。
 */
void Mc02Can_Poll(void)
{
    if (!inited) return;
    (void)Mc02Can_TimeUs64(); /* 维持 DWT 回绕扩展连续 */
    for (unsigned b = 0; b < 3u; ++b) {
        poll_tx_events(b);
        poll_errors(b);
    }
    /* CAN3接收唯一正常入口，CAN1/2继续由中断搬运，避免同一FIFO并行消费。 */
    drain_rx_hw(2u);
}

/**
 * @brief 在临界区复制队首完整帧并推进读指针，避免 ISR 写入与板级任务出队交错。
 */
bool Mc02Can_TakeRxBus(uint8_t bus, Mc02CanFrame *out)
{
    if (!out || bus < 1u || bus > 3u) return false;
    Mc02RxQueue *q = &rxq[bus - 1u];
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (q->tail == q->head) {
        __set_PRIMASK(primask);
        return false;
    }
    *out = q->q[q->tail];
    q->tail = (uint16_t)((q->tail + 1u) % MC02_CAN_RXQ_SIZE);
    __set_PRIMASK(primask);
    return true;
}

/**
 * @brief 从总线 1 向总线 3 扫描，取到第一帧即返回；跨总线按扫描顺序出队。
 */
bool Mc02Can_TakeRx(Mc02CanFrame *out)
{
    if (!out) return false;
    for (uint8_t b = 1u; b <= 3u; ++b)
        if (Mc02Can_TakeRxBus(b, out)) return true;
    return false;
}

/**
 * @brief HAL 在 FDCAN 中断中调用，按句柄定位物理端口后搬运 FIFO0 中的帧。
 * @param[in] hfdcan 触发接收中断的已绑定句柄。
 * @param[in] RxFifo0ITs FIFO0 事件位图，含丢帧位时清标志并累计硬件丢帧。
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    const int bi = bus_index_from_handle(hfdcan);
    if (bi < 0) return;
    if (RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) {
        g_mc02_can_stats.rx_fifo_lost[bi]++;
        __HAL_FDCAN_CLEAR_FLAG(hfdcan, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
    }
    drain_rx_hw((unsigned)bi);
}

/**
 * @brief HAL 在错误中断中调用，分别累计错误事件并重新读取当前硬件状态。
 * @param[in] hfdcan 发生错误事件的 FDCAN 句柄。
 * @param[in] ErrorStatusITs 中断事件位图，一次回调可以同时带多个错误位。
 */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    const int bi = bus_index_from_handle(hfdcan);
    if (bi < 0) return;
    if (ErrorStatusITs & FDCAN_IT_BUS_OFF) g_mc02_can_stats.bus_offs[bi]++;
    if (ErrorStatusITs & FDCAN_IT_ERROR_PASSIVE) g_mc02_can_stats.error_passive[bi]++;
    if (ErrorStatusITs & FDCAN_IT_ERROR_WARNING) g_mc02_can_stats.error_warnings[bi]++;
    poll_errors((unsigned)bi);
}
