/**
  * @file    Mc02CanBus.h
  * @brief   H723 三路共享 FDCAN 队列、时标、发送事务和诊断计数。
  */
#ifndef MC02_CAN_BUS_H
#define MC02_CAN_BUS_H  /*!< 防止重复包含 Mc02CanBus.h。 */

#include "Mc02CanProtocol.h"
#include "fdcan.h"
#include <stdbool.h>
#include <stdint.h>

/* 三路 CAN 由本模块统一管理，角色与设备路由见 Mc02CanProtocol.h。
 * CAN1/2由ISR、CAN3由Mc02Can_Poll读取FIFO并记DWT时标，应用在板级任务消费队列。
 * TX 使用 Event FIFO 的 MessageMarker 判定真实完成，入队不等于 TXOK。
 * 本轮保留既有 Mc02Can_* 接口和统计字段，便于历史日志与专项对照。
 */

#define MC02_CAN_RXQ_SIZE 64u  /*!< 每路软件接收环形队列的槽数，保留一个空槽，有效容量 63 帧。 */
#define MC02_CAN_TX_TIMEOUT_US 3000u  /*!< 总线驱动等待发送完成的超时阈值，µs。 */

typedef struct {
    uint8_t bus;        /* 1=CAN1, 2=CAN2, 3=CAN3 */
    uint16_t id;  /*!< 经典 CAN 标准帧标识符。 */
    uint8_t dlc;  /*!< 有效载荷长度，字节。 */
    uint8_t data[8];  /*!< 原始载荷，前 dlc 个字节有效。 */
    uint64_t rx_us;     /* 从硬件FIFO读出的64位连续微秒时标，CAN3为轮询采样时刻 */
} Mc02CanFrame;

typedef struct {
    /* 每总线（索引 bus-1）统计 */
    uint32_t rx_frames[3];       /* ISR或轮询从硬件FIFO读到的全部数据帧 */
    uint32_t rx_accepted[3];     /* 通过协议路由进入队列 */
    uint32_t rx_rejected[3];     /* 路由/帧格式拒绝 */
    uint32_t rx_fifo_lost[3];    /* 硬件 RX FIFO0 溢出丢帧事件 */
    uint32_t rx_queue_drops[3];  /* 软件队列满 */
    uint32_t rx_queue_peak[3];   /* 软件队列峰值深度 */
    uint32_t bad_frames[3];      /* 非经典标准帧/长度非法 */
    uint32_t tx_requests[3];     /* 到达 SendRequest 的请求 */
    uint32_t tx_accepted[3];     /* 成功写入 FDCAN TX FIFO */
    uint32_t tx_completed[3];    /* Tx Event 报告真实 TXOK */
    uint32_t tx_failed[3];       /* 入队失败/Tx Event 失败/超时 */
    uint32_t tx_rejected[3];     /* 协议白名单拒绝 */
    uint32_t tx_pending[3];      /* 当前在途等待 TX Event 的请求数 */
    uint32_t tx_busy[3];         /* 在途请求占用 */
    uint32_t tx_timeouts[3];     /* 等待 TX 完成超时 */
    uint32_t tx_event_lost[3];   /* Tx Event FIFO 溢出 */
    uint32_t bus_offs[3];        /* observed bus-off 事件计数 */
    uint32_t error_passive[3];  /*!< 进入中断处理的 Error Passive 事件累计次数。 */
    uint32_t error_warnings[3];  /*!< 进入中断处理的 Error Warning 事件累计次数。 */
    uint8_t  bus_off[3];  /*!< 最近读取 PSR 时是否处于 Bus Off，按总线下标存储。 */
    uint8_t  error_passive_active[3];  /*!< 最近读取 PSR 时的错误被动状态。 */
    uint8_t  error_warning_active[3];  /*!< 最近读取 PSR 时的错误警告状态。 */
    /* 最近被拒绝帧（用于联检查明未知 ID/协议） */
    uint16_t last_rejected_id[3];  /*!< 最近拒收帧的标准 ID。 */
    uint8_t  last_rejected_dlc[3];  /*!< 最近拒收帧记录的载荷长度，字节。 */
    uint8_t  last_rejected_data[3][8]; /*!< 各总线最近一次拒收的八字节载荷快照。 */
    uint8_t  last_rejected_verdict[3];  /*!< 最近一次拒收原因，取 Mc02CanVerdict 枚举值。 */
    uint64_t last_rejected_us[3];  /*!< 最近一次拒收的驱动读取时刻，µs。 */
    uint64_t last_rx_us[3];  /*!< 驱动最近成功从硬件 FIFO 读出帧的时刻，µs，包含随后被拒的帧。 */
    uint64_t last_tx_done_us[3];  /*!< 最近匹配到硬件 TX Event 的处理时刻，µs。 */
    uint32_t last_tx_event_type[3]; /* 调试：最近 Tx Event 原始 EventType */
} Mc02CanStats;

/* 每总线单在途请求；调用方保留请求并轮询 Pending。
 * Flags: FDCAN_TX_EVENT=真实发送成功；0=失败/超时/中止。 */
typedef struct {
    uint32_t Flags;  /*!< Pending 清零后检查 FDCAN_TX_EVENT 位，表示观察到成功发送事件。 */
    uint8_t Pending;  /*!< 驱动仍在跟踪该请求时为 1，完成或软件超时后为 0。 */
    uint8_t Bus;  /*!< 受理请求的物理总线号，1 至 3。 */
    uint8_t reserved[2];  /*!< 保留字段，不参与当前发送结果判断。 */
    uint64_t SubmitUs;  /*!< 硬件发送 FIFO 受理后的本地微秒时标。 */
    uint64_t DoneUs;  /*!< 处理完成事件或软件超时的本地微秒时标，初始为零。 */
} Mc02CanTxRequest;

extern volatile Mc02CanStats g_mc02_can_stats;

/**
 * @brief 上电时绑定三个已完成CubeMX初始化的外设，启动队列和CAN1/2中断，CAN3采用任务轮询。
 * @param[in] can1 FDCAN1 硬件句柄，逻辑总线号 1。
 * @param[in] can2 FDCAN2 硬件句柄，逻辑总线号 2。
 * @param[in] can3 FDCAN3 硬件句柄，逻辑总线号 3。
 * @return 三路初始化且消息 RAM 布局通过为 HAL_OK。句柄为空或底层步骤失败返回 HAL_ERROR。
 */
HAL_StatusTypeDef Mc02Can_Init(FDCAN_HandleTypeDef *can1, FDCAN_HandleTypeDef *can2,
                               FDCAN_HandleTypeDef *can3);
/**
 * @brief 板级任务维护微秒时基，检查三路发送和错误，最多取16帧CAN3数据。未初始化时直接返回。
 */
void Mc02Can_Poll(void);
/**
 * @brief 按 CAN1、CAN2、CAN3 的顺序取出首个可用帧，每次最多一帧。
 * @param[out] out 可写帧对象，bus指明来源，rx_us为ISR或轮询从FIFO取出时的微秒时标。
 * @return 已复制并移出队列为 true。空指针或三路都没有帧返回 false，保留原输出。
 */
bool Mc02Can_TakeRx(Mc02CanFrame *out);
/**
 * @brief 板级任务从指定总线的软件队列取出最早入队的一帧。
 * @param[in] bus 物理总线号 1 至 3。
 * @param[out] out 可写帧对象，只有成功时才被覆盖。
 * @return 成功为 true。队列空、总线号无效或输出为空时为 false。
 */
bool Mc02Can_TakeRxBus(uint8_t bus, Mc02CanFrame *out);
/**
 * @brief 向指定总线的硬件 FIFO 提交一笔发送，由板级任务继续轮询完成结果。
 * @param[in] bus 物理总线号 1 至 3，每路同时跟踪一笔请求。
 * @param[in] id 经典 CAN 标准帧 ID，需通过本板角色和端口的发送校验。
 * @param[in] dlc 有效载荷长度，0 至 8 字节，并须满足对应帧要求。
 * @param[in] data 非空的 8 字节载荷缓冲，提交期间有效。
 * @param[in,out] request 由调用者分配，受理后驱动持有其地址直至 Pending 清零。
 * @return HAL_OK 表示已入队。该总线仍有在途请求时为 HAL_BUSY，参数、路由或硬件入队失败时为 HAL_ERROR。
 */
HAL_StatusTypeDef Mc02Can_SendRequest(uint8_t bus, uint16_t id, uint8_t dlc,
                                      const uint8_t data[8], Mc02CanTxRequest *request);
/**
 * @brief 使用总线自带的请求对象提交一帧，适用于调用者只需查看入队结果的场合。
 * @param[in] bus 物理总线号 1 至 3。
 * @param[in] id 标准帧 ID。
 * @param[in] dlc 载荷长度，字节。
 * @param[in] data 非空的 8 字节载荷缓冲。
 * @return 仅当 Mc02Can_SendRequest 返回 HAL_OK 时为 true。
 */
bool Mc02Can_Send(uint8_t bus, uint16_t id, uint8_t dlc, const uint8_t data[8]);
/**
 * @brief 板级任务读取三路 TX Event，按标记回写请求，处理发送超时及总线错误。
 */
void Mc02Can_TxPoll(void);
/**
 * @brief 申请硬件中止对应的在途发送；调用方继续轮询最终结果。
 * @param[in,out] request 提交时使用的同一请求对象。空指针或 Pending 已清零时直接返回。
 */
void Mc02Can_Abort(Mc02CanTxRequest *request);
/**
 * @brief 读取初始化 DWT 后的软件累计微秒时标，板级任务与中断共享。
 * @return 64 位时间，µs。两次更新间隔须短于一次硬件计数器回绕。
 */
uint64_t Mc02Can_TimeUs64(void);
/**
 * @brief 读取当前微秒时标的低 32 位，供短周期无符号时间差计算。
 * @return 从同一 DWT 时基截取的微秒数，约 71.6 分钟回绕。
 */
uint32_t Mc02Can_Micros(void);
/**
 * @brief 在临界区内清零三路诊断统计。队列和发送请求的生命周期由收发接口管理。
 */
void Mc02Can_ResetStats(void);
/**
 * @brief 检查 HAL 为三路 FDCAN 计算的消息 RAM 区间是否有效。
 * @return 所有句柄有效、区间非空、未越界且两两不重叠时为 true。
 */
bool Mc02Can_MessageRamLayoutOk(void);

#endif
