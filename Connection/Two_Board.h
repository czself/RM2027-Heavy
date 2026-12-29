/**
  * @file    Two_Board.h
  * @brief   CAN3 板间协议 v2、会话与动作许可。
  */
#ifndef TWO_BOARD_H
#define TWO_BOARD_H  /*!< 防止重复包含 Two_Board.h。 */
#include <stdbool.h>
#include <stdint.h>

/* 重装 MC02 板间链路 v2（板1底盘 <-> 板2 Pitch），两板 CAN3 直连
 * 经典 CAN 标准帧 1Mbit/s，DLC8，小端；周期20ms，超时100ms。
 * 0x310 板1->板2 请求；0x311 板2->板1 状态。
 * 字节: [0]ver=2 [1]type(0x11请求/0x12状态) [2]seq(1..255,0保留) [3]flags
 *       [4]请求参数/状态fault_code [5]bit7新会话声明/低位状态mode [6]回显对端最近有效seq [7]crc8(0x07,byte0..6)
 * 状态机：peer_online=收到合法序号帧并在100ms内；echo_ok=对端回显确认了本端近期确实发出的序号；
 * session_valid=双向回显握手成立；action permit 需 session_valid+echo_ok+新鲜+明确请求标志。
 * 超时/对端重启撤销跨板许可和旧请求(仅保留状态查询)；恢复需新握手并由调用方重新给授权。
 * 序号1..255循环，接受有限前向窗口(1..64)；重复相邻seq不刷新超时；0/滞后/窗外拒收。
 * 超时后的重同步帧必须回显“超时之后”本端发出的序号，延迟旧帧/单向心跳不能恢复。 */

#define LINK_VERSION 0x02u  /*!< 板间协议版本字节，当前使用 v2。 */
#define LINK_ID_B1_TO_B2 0x310u  /*!< CAN3 上板1发往板2的请求标准帧 ID。 */
#define LINK_ID_B2_TO_B1 0x311u  /*!< CAN3 上板2发往板1的状态标准帧 ID。 */
#define LINK_MSG_REQUEST 0x11u  /*!< 载荷第 2 字节的消息类型值，表示板1请求。 */
#define LINK_MSG_STATUS  0x12u  /*!< 载荷第 2 字节的消息类型值，表示板2状态。 */
#define LINK_DLC 8u  /*!< 板间协议的固定载荷长度，字节。 */
#define LINK_PERIOD_US 20000u  /*!< 两次生成周期报文之间的最短时间，µs。 */
#define LINK_TIMEOUT_US 100000u  /*!< 对端接收与双向回显的新鲜度超时阈值，µs。 */
#define LINK_ECHO_MAX_AGE_US LINK_TIMEOUT_US  /*!< 查找本端已发送记录时允许的最大年龄，µs。 */
#define SEQ_WINDOW 64u  /*!< 接收序号允许的最大前进距离，按 1 至 255 的序号环计算。 */
#define ECHO_HIST 8u  /*!< 本端已完成发送的回显历史容量，条。 */

#define REQ_STATUS       0x01u  /*!< 板1请求字段 bit0，置位表示查询状态。 */
#define REQ_DIAL_PERMIT  0x02u  /*!< 板1请求字段 bit1，表示该项许可申请已置位。 */
#define REQ_FLAGS_ALL    (REQ_STATUS | REQ_DIAL_PERMIT)  /*!< 板1请求字段允许的标志位集合。 */

#define ST_ONLINE        0x01u  /*!< 板2状态字段 bit0，表示本板在线。 */
#define ST_LOCAL_FAULT   0x02u  /*!< 板2状态字段 bit1，表示本地故障。 */
#define ST_FRICTION_VALID 0x04u  /*!< 板2状态字段 bit2，表示对应设备组反馈有效。 */
#define ST_UPPER_VALID   0x08u  /*!< 板2状态字段 bit3，表示上装状态有效。 */
#define ST_DIAL_READY    0x10u  /*!< 板2状态字段 bit4，表示对应设备已准备。 */
#define ST_FLAGS_ALL     (ST_ONLINE | ST_LOCAL_FAULT | ST_FRICTION_VALID | ST_UPPER_VALID | ST_DIAL_READY)  /*!< 板2状态字段允许的标志位集合。 */

#define BOARD1 1u  /*!< 链路角色编号 1，对应底盘板。 */
#define BOARD2 2u  /*!< 链路角色编号 2，对应上装板。 */

/** @brief 单条发送历史，由完成事件写入，收到回显时查询。 */
typedef struct {
    uint8_t seq;     /*!< 本端已完成发送的序号。 */
    uint8_t valid;   /*!< 非零表示该槽已写入有效记录。 */
    uint32_t us;     /*!< 服务层处理成功发送的时刻，µs。 */
} EchoRec;

typedef struct {
    uint8_t role;  /*!< 本实例所属板，决定发送和接收的报文方向。 */
    uint8_t tx_next_seq;     /* 下一次发送使用的序号（1..255） */
    uint8_t tx_pending_seq;  /* 已 poll 未 commit 的序号 */
    uint8_t tx_last_seq;     /* 最近一次成功提交的发送序号 */
    uint8_t rx_last_seq;  /*!< 最近接受的对端序号，用于下一帧回显。 */
    uint8_t rx_timeout_seq; /* 超时瞬间保留的上一有效序号，供同会话续接 */
    bool rx_seen;  /*!< 当前接收序列已有有效基准，后续帧可检查重复和前进距离。 */
    bool peer_online;  /*!< 接收方向已观察到合法新帧，在接收超时时清零。 */
    bool echo_ok;  /*!< 本端近期已完成发送的序号被对端有效回显。 */
    bool session_valid;  /*!< 当前双向会话通过回显检查。 */
    bool resync_pending;  /*!< 失联后等待对端首个可接受的恢复帧。 */
    bool awaiting_session;    /* 需确认超时会话之后本端新发送的回显才建立会话 */
    bool startup_flag;        /* 本端新会话声明：上电/超时/对端重启后保持置位直到双向握手确认 */
    bool peer_boot_active;    /* 已看到对端startup声明，持续帧不重复重置 */
    uint32_t peer_boot_resets;  /*!< 检测到对端新会话声明的次数，包括首次启动声明。 */
    uint32_t resync_since_us;  /*!< 进入重同步的本地时刻，µs，用于识别断线前已入队的旧帧。 */
    uint32_t session_since_us;  /*!< 等待新会话时匹配发送历史的时间下界，µs。 */
    uint32_t echo_tx_us;      /* 最近被有效回显的本端发送时刻（不因重复回显刷新） */
    uint32_t last_tx_us;  /*!< 上次生成周期帧的时刻，µs，用于判断下个发送周期。 */
    uint32_t last_rx_us;  /*!< 最近接受新帧的驱动接收时标，µs，普通重复帧不更新。 */
    uint32_t last_echo_ok_us;  /*!< 服务层最近接受有效回显的处理时刻，µs。 */
    uint32_t session_count;  /*!< 在重同步分支中凭有效回显重建会话的次数。 */
    uint8_t rx_flags;  /*!< 最近接受的对端标志字段，按发送方角色解释。 */
    uint8_t rx_fault;  /*!< 最近接受帧的第 5 字节，板2上报故障码，板1请求中保留为零。 */
    uint8_t rx_echo;  /*!< 对端最近报告已接收的本端序号，零表示没有序号。 */
    EchoRec hist[ECHO_HIST];  /*!< 成功发送历史，保存序号和完成处理时刻以匹配对端回显。 */
    uint8_t hist_head;  /*!< 下一条发送历史记录的写入位置，循环覆盖最早条目。 */
    uint32_t tx_frames;      /* 已提交发送帧数 */
    uint32_t rx_frames;  /*!< 协议接受的新帧累计数，含新会话和重同步帧。 */
    uint32_t rx_duplicates;  /*!< 普通接收路径观察到相邻重复序号的次数。 */
    uint32_t rx_bad;  /*!< 格式、校验或字段组合不合法的帧数。 */
    uint32_t rx_stale;  /*!< 因排队时间、接收时序或序号窗口而拒收的帧数。 */
    uint32_t rx_timeouts;  /*!< 接收方向由在线转为超时的次数。 */
    uint8_t local_flags;  /*!< 板2维护的本地状态位快照，供下一次生成周期帧使用。 */
    uint8_t local_fault;  /*!< 板2本地故障码，零表示无已报告故障。 */
    uint8_t local_mode;  /*!< 板2本地模式，保存输入低两位。 */
    uint8_t req_flags;  /*!< 板1本地请求状态，供下一帧生成时取样。 */
    bool req_dirty;           /* 请求动作位改变后尚未发出新的请求帧 */
    bool req_confirmed;       /* 已收到对“本次请求之后发送”的新确认 */
    uint8_t req_generation;   /* 动作请求代次，避免在途旧帧被误认作新请求 */
    uint8_t tx_pending_req_flags;  /*!< 生成当前在途帧时保存的请求标志快照。 */
    uint8_t tx_pending_req_generation;  /*!< 生成当前在途帧时的请求代次，提交完成时对照。 */
    uint32_t req_min_tx_us;  /*!< 当前请求可匹配回显的最早发送完成时刻，µs，零表示尚无基准。 */
} Link;

/**
 * @brief 上电时建立本板链路实例，重新初始化会清空该实例原有历史。
 * @param[out] l 非空、可写的协议状态，须跨服务周期保存。
 * @param[in] role 本端角色 BOARD1 或 BOARD2。
 * @param[in] now_us 本次初始化时刻，DWT 微秒时标低 32 位。
 */
void link_init(Link *l, uint8_t role, uint32_t now_us);
/**
 * @brief 计算协议载荷首七字节的传输校验值。
 * @param[in] d 七个可读字节，按帧内原始顺序传入。
 * @return 应写入或核对的第八字节 CRC8。
 */
uint8_t link_crc8(const uint8_t d[7]);
/**
 * @brief 构造一帧协议载荷，CAN ID 由发送服务选择。
 * @param[in] role 发送方 BOARD1 或 BOARD2。
 * @param[in] seq 本端序号 1 至 255。
 * @param[in] flags 本角色的状态或请求位图。
 * @param[in] arg4 请求保留字节或状态故障码。
 * @param[in] arg5 包含新会话声明和本角色的模式字段。
 * @param[in] echo 最近收到的对端序号，未收到时为零。
 * @param[out] out 至少八个可写字节。
 * @return 成功为 true。输出为空、角色无效或序号为零时为 false。
 */
bool link_encode(uint8_t role, uint8_t seq, uint8_t flags, uint8_t arg4,
                    uint8_t arg5, uint8_t echo, uint8_t out[8]);
/**
 * @brief 服务层在无在途发送时调用，达到发送周期后生成待发载荷。
 * @param[in,out] l 本端状态，保存本次待确认序号和请求快照。
 * @param[in] now_us 本轮服务时刻，µs。
 * @param[out] out_id 本板发送方向的标准 CAN ID。
 * @param[out] out_data 至少八字节，供驱动提交的载荷。
 * @return 已生成帧为 true，尚未到期或参数指针为空为 false。
 */
bool link_poll_tx(Link *l, uint32_t now_us, uint16_t *out_id, uint8_t out_data[8]);
/**
 * @brief 服务层观察到成功 TX Event 后调用，将本帧写入可供回显匹配的历史。
 * @param[in,out] l 当前发送实例。
 * @param[in] seq 已完成发送的序号，须等于当前待确认序号。
 * @param[in] now_us 服务层处理完成事件的时刻，µs。
 */
void link_commit_tx(Link *l, uint8_t seq, uint32_t now_us);
/**
 * @brief 撤销本次协议待发记录，保留最近成功序号与发送历史。
 * @param[in,out] l 当前发送实例，空指针直接返回。
 */
void link_abort_tx(Link *l);
/**
 * @brief 板级任务解析从 CAN3 软件队列取出的对端帧并更新接收状态。
 * @param[in,out] l 接收方的协议实例。
 * @param[in] id 帧头中的标准 CAN ID。
 * @param[in] data 已收到的协议载荷，合法帧为八字节。
 * @param[in] dlc 有效载荷长度，字节。
 * @param[in] frame_us 驱动从硬件 FIFO 读出此帧的时刻，µs。
 * @param[in] now_us 本轮处理时刻，使用与 frame_us 相同的时基。
 * @return 1 表示接受一帧新数据，0 表示普通重复帧，-1 表示拒收。
 */
int link_rx(Link *l, uint16_t id, const uint8_t data[8], uint8_t dlc,
               uint32_t frame_us, uint32_t now_us);
/**
 * @brief 每轮处理完接收队列后更新在线和回显有效期。
 * @param[in,out] l 本板协议实例，超时会更新会话状态。
 * @param[in] now_us 当前微秒时刻，以无符号时间差判定超时。
 */
void link_tick(Link *l, uint32_t now_us);
/**
 * @brief 板2更新本地状态快照，下次生成状态帧时读取。
 * @param[in,out] l 板2实例，空指针或其他角色直接返回。
 * @param[in] flags 本地状态位图，未定义位被屏蔽。
 * @param[in] fault 本地故障码，零表示正常。
 * @param[in] mode 本地模式，仅保存低两位。
 */
void link_set_board2_local(Link *l, uint8_t flags, uint8_t fault, uint8_t mode);
/**
 * @brief 板1更新待上报的本地请求状态，保留状态查询。
 * @param[in,out] l 板1实例，空指针或其他角色直接返回。
 * @param[in] req_flags 请求位图，未定义位被屏蔽。
 */
void link_set_board1_request(Link *l, uint8_t req_flags);
/**
 * @brief 读取当前链路判断结果，时效取决于持续执行接收和超时轮询。
 * @param[in] l 本端只读状态快照。
 * @param[in] req_mask 需要核对的本地请求位。
 * @param[in] status_mask 需要核对的对端状态位。
 * @return 当前会话与指定状态检查全部通过时为 true。
 */
bool link_can_act(const Link *l, uint8_t req_mask, uint8_t status_mask);
#endif
