/**
  * @file    Mc02CanProtocol.h
  * @brief   设备帧校验、编解码和双板总线路由，无 HAL 依赖。
  */
#ifndef MC02_CAN_PROTOCOL_H
#define MC02_CAN_PROTOCOL_H  /*!< 防止重复包含 Mc02CanProtocol.h。 */

#include <stdbool.h>
#include <stdint.h>

/**
 * 双板当前路由由 MC02_DUAL_BOARD 与 MC02_BOARD_ROLE 选择。
 * 板1 CAN1 为四麦轮，CAN2 为达妙 ID1--4，ID5 拨盘预留。
 * 板2 CAN1 为双摩擦轮 ID1/2，CAN2 为龙门架、Pitch 和自锁。
 * 两板 CAN3 仅传递 0x310/0x311 链路帧。
 * 下列 MC02_CAN3_* 设备常量保留单板基线名称，双板的达妙位于板1 CAN2。
 * 接收和发送都按控制板角色、物理总线和帧类型独立校验。
 */

#define MC02_CAN_BUS_COUNT 3u  /*!< 三路物理 FDCAN 总线的数量，用于数组长度。 */
#define MC02_CAN_BUS1 1u  /*!< FDCAN1 的逻辑总线号，接口参数 bus 使用从 1 开始的编号。 */
#define MC02_CAN_BUS2 2u  /*!< FDCAN2 的逻辑总线号，接口参数 bus 使用从 1 开始的编号。 */
#define MC02_CAN_BUS3 3u  /*!< FDCAN3 的逻辑总线号，双板模式用作板间链路。 */

/* CAN1: 四麦轮 + 双摩擦轮 */
#define MC02_CAN1_WHEEL_COUNT        4u  /*!< 四个行走麦轮的数量，台。 */
#define MC02_CAN1_FRICTION_COUNT     2u  /*!< 旧单板 CAN1 配置中的双轮设备数，台。 */
#define MC02_CAN1_SLOT_COUNT         6u  /*!< 旧单板 CAN1 设备位置总数，含四个行走轮和两个预留位置。 */
#define MC02_CAN1_GROUP_1_4_ID       0x200u  /*!< C620 电调 ID1 至 ID4 的组指令标准帧 ID。 */
#define MC02_CAN1_GROUP_5_8_ID       0x1FFu  /*!< C620 电调 ID5 至 ID8 的组指令标准帧 ID，旧单板使用。 */
#define MC02_CAN1_FB_FIRST_ID        0x201u  /*!< 旧单板 CAN1 大疆反馈白名单的起始标准帧 ID，含边界。 */
#define MC02_CAN1_FB_LAST_ID         0x206u  /*!< 旧单板 CAN1 大疆反馈白名单的末尾标准帧 ID，双板另按角色筛选。 */

/* CAN2: 三龙门架 + M2006自锁 + Pitch */
#define MC02_CAN2_SLOT_COUNT         5u  /*!< 上装总线设备位置数，含三个龙门架轴、锁和俯仰轴。 */
#define MC02_CAN2_GROUP_1_4_ID       0x200u  /*!< 上装总线第一组指令的标准帧 ID。 */
#define MC02_CAN2_GROUP_5_8_ID       0x1FFu  /*!< 上装总线第二组指令的标准帧 ID。 */
/* CAN2 离散允许反馈：左/右/上龙门架 0x201/202/203、自锁 0x205、Pitch 0x208 */
#define MC02_CAN2_FB_GANTRY_LEFT_ID  0x201u  /*!< 左龙门架升降轴的反馈标准帧 ID。 */
#define MC02_CAN2_FB_GANTRY_RIGHT_ID 0x202u  /*!< 右龙门架升降轴的反馈标准帧 ID。 */
#define MC02_CAN2_FB_GANTRY_UP_ID    0x203u  /*!< 龙门架前伸轴的反馈标准帧 ID。 */
#define MC02_CAN2_FB_LOCK_ID         0x205u  /*!< 自锁轴的反馈标准帧 ID。 */
#define MC02_CAN2_FB_PITCH_ID        0x208u  /*!< 俯仰轴的候选反馈标准帧 ID，按当前路由配置。 */

/* CAN3: 达妙最终编号 1-4 实装 + 5 拨弹预留 */
#define MC02_CAN3_DEV_FIRST          1u  /*!< 达妙规划设备号下界，含边界，双板实际位于板1 CAN2。 */
#define MC02_CAN3_DEV_LAST           5u  /*!< 达妙规划设备号上界，含预留地址。 */
#define MC02_CAN3_DEV_COUNT          5u  /*!< 达妙规划地址数量，包括预留设备。 */
#define MC02_CAN3_ID_TRACK_RIGHT     1u  /*!< 右履带驱动器的设备号。 */
#define MC02_CAN3_ID_TRACK_LEFT      2u  /*!< 左履带驱动器的设备号。 */
#define MC02_CAN3_ID_JOINT_RIGHT     3u  /*!< 右后腿关节驱动器的设备号。 */
#define MC02_CAN3_ID_JOINT_LEFT      4u  /*!< 左后腿关节驱动器的设备号。 */
#define MC02_CAN3_ID_DIAL_RESERVED   5u  /*!< 预留设备号，当前双板正常构建未纳入活动设备集合。 */
#define MC02_CAN3_MASTER_ID          0x000u  /*!< 达妙设备共享的主机反馈标准帧 ID。 */
#define MC02_CAN3_REGISTER_ID        0x7FFu  /*!< 达妙寄存器访问使用的标准帧 ID。 */
#define MC02_CAN3_READ_MAGIC         0x33u  /*!< 达妙寄存器读取操作码，位于载荷第 3 字节。 */
#define MC02_CAN3_CTRL_MAGIC         0x55u  /*!< 达妙寄存器写入操作码，仅供独立写配置工具校验。 */
#define MC02_CAN3_SAVE_MAGIC         0xAAu  /*!< 达妙寄存器保存操作码，仅供独立写配置工具校验。 */
/* 本轮活动设备 1-4（履带1/2、关节3/4）；拨弹 ID5 只保留量程配置，不参与扫描/运动 */
#define MC02_CAN3_ACTIVE_DEV_MASK    ((1u << 1) | (1u << 2) | (1u << 3) | (1u << 4))  /*!< 活动设备位图，bit n 对应设备号 n，包含 ID1 至 ID4。 */
#ifdef MC02_CAN_ID_TOOL
/* 改号工具（只读/写共用）：允许扫描/访问旧1..8地址；禁止任何 MIT 运动帧 */
#define MC02_CAN3_TOOL_DEV_MASK      ((1u << 1) | (1u << 2) | (1u << 3) | (1u << 4) | \
                                      (1u << 5) | (1u << 6) | (1u << 7) | (1u << 8))  /*!< 配置工具允许访问 ID1 至 ID8，bit n 对应设备号 n。 */
#define MC02_CAN3_MOTION_DEV_MASK    0u  /*!< 配置工具的运动设备位图为零，所有运动帧均被拒绝。 */
#define MC02_CAN3_READ_DEV_MASK      MC02_CAN3_TOOL_DEV_MASK  /*!< 允许只读查询的设备位图，bit n 对应设备号 n，按构建模式取设备集合。 */
#else
#define MC02_CAN3_TOOL_DEV_MASK      MC02_CAN3_ACTIVE_DEV_MASK  /*!< 正常构建的合法达妙设备集合，沿用活动设备位图。 */
#define MC02_CAN3_MOTION_DEV_MASK    MC02_CAN3_ACTIVE_DEV_MASK  /*!< 正常构建允许运动帧校验的设备位图，bit n 对应设备号 n。 */
#define MC02_CAN3_READ_DEV_MASK      MC02_CAN3_ACTIVE_DEV_MASK  /*!< 允许只读查询的设备位图，bit n 对应设备号 n，按构建模式取设备集合。 */
#endif

/* 达妙量程：PMAX 12.5 rad；履带(1/2)与拨弹(5) DM4310 VMAX 30/TMAX 10；
 * 关节(3/4) DM4340 VMAX 10/TMAX 28。 */
#define MC02_DM_PMAX_RAD             12.5f  /*!< MIT 位置双极编码的正向满量程，rad。 */
#define MC02_DM4310_VMAX_RADPS       30.0f  /*!< DM4310 速度双极编码的正向满量程，rad/s。 */
#define MC02_DM4310_TMAX_NM          10.0f  /*!< DM4310 力矩双极编码的正向满量程，N·m，运行限矩单独设置。 */
#define MC02_DM4340_VMAX_RADPS       10.0f  /*!< DM4340 速度双极编码的正向满量程，rad/s。 */
#define MC02_DM4340_TMAX_NM          28.0f  /*!< DM4340 力矩双极编码的正向满量程，N·m，运行限矩单独设置。 */

typedef enum {
    MC02_CAN_OK = 0,
    MC02_CAN_REJECT_FRAME_TYPE, /* 非经典/标准数据帧 */
    MC02_CAN_REJECT_ID,         /* 本总线非白名单 ID */
    MC02_CAN_REJECT_DLC,        /* 长度不符 */
    MC02_CAN_REJECT_PAYLOAD     /* ID 合法但负载/设备号/读写类型非法 */
} Mc02CanVerdict;

typedef struct {
    uint16_t angle_raw;  /*!< 转子单圈角度原始码，C620 标称每圈 8192 码。 */
    int16_t rpm;  /*!< 有符号转子转速，rpm，尚未按安装方向及减速比换算。 */
    int16_t current_raw;  /*!< 电调反馈的有符号电流原始值。 */
    uint8_t temp_c;  /*!< 电调反馈温度，°C。 */
} Mc02C620Feedback;

typedef struct {
    uint8_t device;  /*!< 共享反馈地址下的设备编号，取载荷首字节低四位。 */
    uint8_t status;      /* data[0] >> 4: 0=失能,1=使能,>1=故障 */
    uint8_t mos_temp;  /*!< 驱动功率器件反馈温度，°C。 */
    uint8_t rotor_temp;  /*!< 电机转子反馈温度，°C。 */
    uint16_t pos_raw;  /*!< 16 位位置原始码，按该设备位置量程换算。 */
    uint16_t vel_raw;  /*!< 12 位速度原始码，由相邻字节拼接。 */
    uint16_t torque_raw;  /*!< 12 位力矩原始码，由相邻字节拼接。 */
    float position_rad;  /*!< 按设备量程换算的有符号位置，rad。 */
    float velocity_radps;  /*!< 按设备量程换算的有符号速度，rad/s。 */
    float torque_nm;  /*!< 按设备量程换算的有符号力矩反馈，N·m。 */
} Mc02DamiaoFeedback;

/**
 * @brief 按交接配置中的设备号查找反馈换算使用的满量程。
 * @param[in] dev 帧内设备号，当前配置范围 1 至 5。
 * @param[out] pmax 正向位置满量程，rad，可为空。
 * @param[out] vmax 正向速度满量程，rad/s，可为空。
 * @param[out] tmax 正向力矩满量程，N·m，可为空。
 * @return 设备在配置范围内为 true，超出范围时返回 false，不写输出。
 */
bool Mc02Can_DamiaoRange(uint8_t dev, float *pmax, float *vmax, float *tmax);

/**
 * @brief CAN 中断读出帧后，按本板角色与物理端口检查是否允许入队。
 * @param[in] bus 物理总线号 1 至 3。
 * @param[in] id 接收的标准帧 ID。
 * @param[in] dlc 有效载荷长度，字节。
 * @param[in] data 已读出的载荷；凡需检查载荷内容的分支均须提供有效缓冲。
 * @param[in] classic_std 驱动已确认经典 CAN 标准数据帧时为 true。
 * @return MC02_CAN_OK 表示放行，其他枚举值指出帧类型、ID、长度或载荷拒收原因。
 */
Mc02CanVerdict Mc02Can_CheckRx(uint8_t bus, uint16_t id, uint8_t dlc,
                               const uint8_t *data, bool classic_std);
/**
 * @brief 驱动入队前按本板角色检查发送请求。
 * @param[in] bus 目标物理总线号 1 至 3。
 * @param[in] id 待提交的标准帧 ID。
 * @param[in] dlc 有效载荷长度，字节。
 * @param[in] data 待发送载荷；需解释载荷的分支要求指针有效。
 * @return MC02_CAN_OK 表示通过该路校验，其余值为具体拒绝原因。
 */
Mc02CanVerdict Mc02Can_CheckTx(uint8_t bus, uint16_t id, uint8_t dlc,
                               const uint8_t *data);

/**
 * @brief 从已接收的八字节反馈中提取转子测量值，调用者先核对总线、帧长和设备。
 * @param[in] id 候选反馈标准 ID，范围 0x201 至 0x208。
 * @param[in] data 可读的八字节反馈载荷。
 * @param[out] out 原始单圈角度码、转子 rpm、电流原始值、温度（°C）。
 * @return 解析成功为 true，空指针或 ID 不在范围内时为 false。
 */
bool Mc02Can_DecodeC620(uint16_t id, const uint8_t data[8], Mc02C620Feedback *out);
/**
 * @brief 把同一设备组的四个有符号值按大端顺序写入八字节载荷。
 * @param[in] current 四个 int16_t 原始给定，按组内槽位顺序。
 * @param[out] out 至少八字节，任一指针为空时直接返回。
 */
void Mc02Can_EncodeC620Group(const int16_t current[4], uint8_t out[8]);
/**
 * @brief 为历史单板配置生成两份独立载荷，保留交接版本的接口。
 * @param[in] wheels 四项按轮位排列的有符号原始值。
 * @param[in] friction 两个设备值，输入数组为空时该组使用零值。
 * @param[out] grp200 第一组八字节缓冲。
 * @param[out] grp1ff 第二组八字节缓冲。
 */
void Mc02Can_BuildCan1Frames(const int16_t wheels[4], const int16_t friction[2],
                             uint8_t grp200[8], uint8_t grp1ff[8]);
/**
 * @brief 将设备反馈的标准帧 ID 映射到本板接收数组。
 * @param[in] id 已接收的标准帧 ID。
 * @return 成功返回数组下标，未知 ID 返回 -1。
 */
int Mc02Can_Can1FrictionSlot(uint16_t id); /* 0=左ID1,1=右ID2,-1=非摩擦轮 */
/**
 * @brief 构造设备组的内存载荷，供调用层单独检查。
 * @param[in] friction 两项有符号原始值，空指针使用零值。
 * @param[out] grp200 八字节输出缓冲，传空指针时跳过写出。
 */
void Mc02Can_BuildCan1FrictionFrames(const int16_t friction[2], uint8_t grp200[8]);
/**
 * @brief 将应用层传入的几组数值整理到两个可写缓冲区。
 * @param[in] gantry 三个龙门架轴的有符号原始值，空指针使用零值。
 * @param[in] lock_cmd 自锁轴协议原始值。
 * @param[in] pitch_cmd 俯仰轴协议原始值。
 * @param[out] grp200 第一组八字节输出。
 * @param[out] grp1ff 第二组八字节输出，各输出由调用方分别保存。
 */
void Mc02Can_BuildCan2Frames(const int16_t gantry[3], int16_t lock_cmd,
                             int16_t pitch_cmd, uint8_t grp200[8], uint8_t grp1ff[8]);

/**
 * @brief 将单个关节的给定换算为协议载荷，量程由调用者提供。
 * @param[in] position_rad 目标位置，rad。
 * @param[in] velocity_radps 目标角速度，rad/s。
 * @param[in] kp 协议位置增益，编码范围 0 至 500。
 * @param[in] kd 协议阻尼增益，编码范围 0 至 5。
 * @param[in] torque_nm 力矩给定，N·m。
 * @param[in] pmax 位置编码的正向满量程，rad，须为有限正数。
 * @param[in] vmax 速度编码的正向满量程，rad/s，须为有限正数。
 * @param[in] tmax 力矩编码的正向满量程，N·m，须为有限正数。
 * @param[out] out 八字节可写缓冲，参数通过检查后才填入。
 * @return 编码成功为 true，输出为空或给定未通过范围检查时为 false。
 */
bool Mc02Can_EncodeDamiaoMIT(float position_rad, float velocity_radps, float kp, float kd,
                             float torque_nm, float pmax, float vmax, float tmax,
                             uint8_t out[8]);
/**
 * @brief 按当前设备配置选择关节量程并生成载荷。
 * @param[in] dev 有效的已配置设备编号，在本构建的允许运动集合中。
 * @param[in] position_rad 目标位置，rad。
 * @param[in] velocity_radps 目标角速度，rad/s。
 * @param[in] kp 位置增益。
 * @param[in] kd 阻尼增益。
 * @param[in] torque_nm 力矩给定，N·m。
 * @param[out] out 八字节可写缓冲。
 * @return 设备不在允许集合、量程查询失败或给定编码失败时为 false。
 */
bool Mc02Can_EncodeDamiaoMITDevice(uint8_t dev, float position_rad, float velocity_radps,
                                   float kp, float kd, float torque_nm, uint8_t out[8]);
/**
 * @brief 生成只读寄存器查询载荷，供调用者提交。
 * @param[in] dev 目标设备编号，还须在当前构建的允许位图内。
 * @param[in] rid 允许读取的寄存器编号。
 * @param[out] out 至少四个可写字节。
 * @return 已填入读取请求为 true，参数或访问范围无效为 false。
 */
bool Mc02Can_EncodeDamiaoRead(uint8_t dev, uint8_t rid, uint8_t out[4]);
/**
 * @brief 根据帧内设备号选择量程，返回诊断原始码和换算后的物理量。
 * @param[in] data 已确认帧类型和长度的八字节反馈。
 * @param[out] out 设备号、状态、温度、位置（rad）、速度（rad/s）和力矩（N·m）等反馈字段。
 * @return 成功为 true。指针为空或设备无对应量程时为 false，保留原输出。
 */
bool Mc02Can_DecodeDamiaoFeedback(const uint8_t data[8], Mc02DamiaoFeedback *out);
/**
 * @brief 把已接收的上装标准反馈 ID 转成应用数组下标。
 * @param[in] id 本物理总线的标准反馈帧标识符。
 * @return 已知设备返回 0 至 4，未知 ID 返回 -1。
 */
int Mc02Can_Can2FeedbackSlot(uint16_t id);

/**
 * @brief 检查寄存器编号是否属于当前工程允许查询的集合。
 * @param[in] rid 达妙寄存器编号。
 * @return 在只读列表内为 true。
 */
bool Mc02Can_RidAllowedRead(uint8_t rid);

#endif
