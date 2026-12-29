#include "Mc02CanProtocol.h"
#if defined(MC02_DUAL_BOARD) && (!defined(MC02_BOARD_ROLE) || ((MC02_BOARD_ROLE != 1) && (MC02_BOARD_ROLE != 2)))
#error "MC02_DUAL_BOARD requires MC02_BOARD_ROLE=1 or 2"
#endif
#include <math.h>
#include <string.h>

#define BIT(n) (1u << (n))  /*!< 生成第 n 位为 1 的掩码，位号从 0 起算。 */

/**
 * @brief 以设备地址选择编码量程，各输出指针独立可选，调用者可只读取关心的一项。
 */
bool Mc02Can_DamiaoRange(uint8_t dev, float *pmax, float *vmax, float *tmax)
{
    if (dev < MC02_CAN3_DEV_FIRST || dev > MC02_CAN3_DEV_LAST) return false;
    const float p = MC02_DM_PMAX_RAD;
    float v, t;
    if (dev == MC02_CAN3_ID_JOINT_RIGHT || dev == MC02_CAN3_ID_JOINT_LEFT) {
        v = MC02_DM4340_VMAX_RADPS;       /* DM4340 后腿关节 3/4 */
        t = MC02_DM4340_TMAX_NM;
    } else {
        v = MC02_DM4310_VMAX_RADPS;       /* DM4310: 履带 1/2、拨弹预留 5 */
        t = MC02_DM4310_TMAX_NM;
    }
    if (pmax) *pmax = p;
    if (vmax) *vmax = v;
    if (tmax) *tmax = t;
    return true;
}

/**
 * @brief 在线性只读列表中匹配寄存器号，未命中时拒绝查询。
 */
bool Mc02Can_RidAllowedRead(uint8_t rid)
{
    /* C 板 lns_config.h LNS_REG_RIDS + LNS_DETAIL_RIDS */
    static const uint8_t allowed[] = {
        8u, 7u, 10u, 14u, 21u, 22u, 23u, 9u,
        1u, 3u, 13u, 16u, 17u, 18u, 19u, 20u, 24u, 30u, 60u, 80u, 81u
    };
    for (unsigned i = 0; i < sizeof allowed; ++i)
        if (allowed[i] == rid) return true;
    return false;
}

/**
 * @brief 判断是否属于大疆八个电调反馈标准 ID 的连续范围。
 */
static bool is_c620_fb_id(uint16_t id)
{
    return id >= 0x201u && id <= 0x208u;
}

#ifdef MC02_DUAL_BOARD
/* TASK-029 CAN3 板间链路标准帧：板1->板2 0x310，板2->板1 0x311 */
#define MC02_LINK_ID_B1_B2 0x310u  /*!< CAN3 上板1发往板2的标准帧 ID。 */
#define MC02_LINK_ID_B2_B1 0x311u  /*!< CAN3 上板2发往板1的标准帧 ID。 */

#endif

#if !defined(MC02_DUAL_BOARD) || MC02_BOARD_ROLE == 1
/**
 * @brief 共享反馈地址上的设备身份取自载荷低四位，再按当前构建设备集合校验。
 */
static Mc02CanVerdict check_damiao_rx(uint16_t id, uint8_t dlc, const uint8_t *data)
{
    (void)id;
    if (id != MC02_CAN3_MASTER_ID) return MC02_CAN_REJECT_ID;
    if (!data) return MC02_CAN_REJECT_PAYLOAD;
#if defined(MC02_CAN_ID_TOOL) && defined(MC02_CAN_CONFIG_WRITE)
    if (dlc == 4u) {
        if (data[1] == 0u && data[2] == MC02_CAN3_SAVE_MAGIC && data[3] == 0x01u) {
            const uint8_t d4 = data[0];
            if (d4 >= 1u && d4 <= 8u && (BIT(d4) & MC02_CAN3_TOOL_DEV_MASK))
                return MC02_CAN_OK;
        }
        return MC02_CAN_REJECT_PAYLOAD;
    }
#endif
    if (dlc != 8u) return MC02_CAN_REJECT_DLC;
    const uint8_t dev = (uint8_t)(data[0] & 0x0fu);
    if (dev < MC02_CAN3_DEV_FIRST || dev > 8u || !(BIT(dev) & MC02_CAN3_TOOL_DEV_MASK))
        return MC02_CAN_REJECT_PAYLOAD;
    return MC02_CAN_OK;
}

/**
 * @brief 按帧类型、目标设备和当前构建允许的操作校验，返回具体的拒绝原因供统计使用。
 */
static Mc02CanVerdict check_damiao_tx(uint16_t id, uint8_t dlc, const uint8_t *data)
{
    if (id == MC02_CAN3_REGISTER_ID) {
        if (!data) return MC02_CAN_REJECT_PAYLOAD;
        const uint8_t dev = data[0];
#if defined(MC02_CAN_ID_TOOL) && defined(MC02_CAN_CONFIG_WRITE)
        if (data[2] == MC02_CAN3_CTRL_MAGIC && data[3] == 8u) {
            if (dlc != 8u) return MC02_CAN_REJECT_DLC;
            if (data[1] != 0x00u || dev < MC02_CAN3_DEV_FIRST || dev > 8u ||
                !(BIT(dev) & MC02_CAN3_TOOL_DEV_MASK)) return MC02_CAN_REJECT_PAYLOAD;
            const uint32_t new_id = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
                                    ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
            if (new_id < 1u || new_id > 15u) return MC02_CAN_REJECT_PAYLOAD;
            return MC02_CAN_OK;
        }
        if (data[2] == MC02_CAN3_SAVE_MAGIC && data[3] == 0x01u) {
            if (dlc != 4u) return MC02_CAN_REJECT_DLC;
            if (data[1] != 0x00u || dev < MC02_CAN3_DEV_FIRST || dev > 8u ||
                !(BIT(dev) & MC02_CAN3_TOOL_DEV_MASK)) return MC02_CAN_REJECT_PAYLOAD;
            return MC02_CAN_OK;
        }
#endif
        if (data[2] == 0xCCu) {
            if (dlc != 8u) return MC02_CAN_REJECT_DLC;
            if (data[1] != 0x00u || dev < MC02_CAN3_DEV_FIRST || dev > 8u ||
                !(BIT(dev) & MC02_CAN3_READ_DEV_MASK)) return MC02_CAN_REJECT_PAYLOAD;
            for (unsigned i = 3u; i < 8u; ++i)
                if (data[i] != 0u) return MC02_CAN_REJECT_PAYLOAD;
            return MC02_CAN_OK;
        }
        if (dlc != 4u) return MC02_CAN_REJECT_DLC;
        if (dev < MC02_CAN3_DEV_FIRST || dev > 8u || !(BIT(dev) & MC02_CAN3_READ_DEV_MASK))
            return MC02_CAN_REJECT_PAYLOAD;
        if (data[1] != 0x00u || data[2] != MC02_CAN3_READ_MAGIC || !Mc02Can_RidAllowedRead(data[3]))
            return MC02_CAN_REJECT_PAYLOAD;
        return MC02_CAN_OK;
    }
    if (id >= MC02_CAN3_DEV_FIRST && id <= MC02_CAN3_DEV_LAST) {
        if (!(BIT(id) & MC02_CAN3_MOTION_DEV_MASK)) return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    return MC02_CAN_REJECT_ID;
}

#endif /* 单板或板1达妙总线路由 */

/**
 * @brief 先检查帧格式，再选角色和端口；相同 ID 在不同物理端口上可有不同含义。
 */
Mc02CanVerdict Mc02Can_CheckRx(uint8_t bus, uint16_t id, uint8_t dlc,
                               const uint8_t *data, bool classic_std)
{
    if (!classic_std) return MC02_CAN_REJECT_FRAME_TYPE;
#ifdef MC02_DUAL_BOARD
#if MC02_BOARD_ROLE == 1
    if (bus == MC02_CAN_BUS1) {
        /* 板1 CAN1 仅四麦轮反馈 0x201..0x204 */
        if (id < 0x201u || id > 0x204u) return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS2) return check_damiao_rx(id, dlc, data);
    if (bus == MC02_CAN_BUS3)
        return (id == MC02_LINK_ID_B2_B1) ? (dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC) : MC02_CAN_REJECT_ID;
#else
    if (bus == MC02_CAN_BUS1) {
        /* 板2 CAN1 仅双摩擦轮反馈：左ID1=0x201、右ID2=0x202（旧5/6 0x205/206拒绝） */
        if (Mc02Can_Can1FrictionSlot(id) < 0) return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS2) {
        if (Mc02Can_Can2FeedbackSlot(id) < 0) return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS3)
        return (id == MC02_LINK_ID_B1_B2) ? (dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC) : MC02_CAN_REJECT_ID;
#endif
    return MC02_CAN_REJECT_ID;
#else
    if (bus == MC02_CAN_BUS1) {
        if (id < MC02_CAN1_FB_FIRST_ID || id > MC02_CAN1_FB_LAST_ID)
            return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS2) {
        /* 允许反馈集合离散：0x201/202/203 龙门架、0x205 自锁、0x208 Pitch */
        if (Mc02Can_Can2FeedbackSlot(id) < 0) return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS3) return check_damiao_rx(id, dlc, data);
#endif
    return MC02_CAN_REJECT_ID;
}

/**
 * @brief 按本板构建角色及目标端口匹配请求，检查每条路由要求的 ID 与 DLC。
 */
Mc02CanVerdict Mc02Can_CheckTx(uint8_t bus, uint16_t id, uint8_t dlc,
                               const uint8_t *data)
{
#ifdef MC02_DUAL_BOARD
#if MC02_BOARD_ROLE == 1
    if (bus == MC02_CAN_BUS1) {
        if (id != MC02_CAN1_GROUP_1_4_ID) return MC02_CAN_REJECT_ID; /* 板1仅四轮 0x200 */
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS2) return check_damiao_tx(id, dlc, data);
    if (bus == MC02_CAN_BUS3)
        return (id == MC02_LINK_ID_B1_B2) ? (dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC) : MC02_CAN_REJECT_ID;
#else
    if (bus == MC02_CAN_BUS1) {
        /* 板2仅摩擦轮 0x200（槽1左ID1/槽2右ID2，槽3/4零）；旧0x1FF拒绝 */
        if (id != MC02_CAN1_GROUP_1_4_ID) return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS2) {
        if (id != MC02_CAN2_GROUP_1_4_ID && id != MC02_CAN2_GROUP_5_8_ID)
            return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS3)
        return (id == MC02_LINK_ID_B2_B1) ? (dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC) : MC02_CAN_REJECT_ID;
#endif
    return MC02_CAN_REJECT_ID;
#else
    if (bus == MC02_CAN_BUS1) {
        if (id != MC02_CAN1_GROUP_1_4_ID && id != MC02_CAN1_GROUP_5_8_ID)
            return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS2) {
        if (id != MC02_CAN2_GROUP_1_4_ID && id != MC02_CAN2_GROUP_5_8_ID)
            return MC02_CAN_REJECT_ID;
        return dlc == 8u ? MC02_CAN_OK : MC02_CAN_REJECT_DLC;
    }
    if (bus == MC02_CAN_BUS3) return check_damiao_tx(id, dlc, data);
    return MC02_CAN_REJECT_ID;
#endif
}

/**
 * @brief 反馈中的多字节字段按高字节在前拼接，转速和电流随后解释为有符号值。
 */
bool Mc02Can_DecodeC620(uint16_t id, const uint8_t data[8], Mc02C620Feedback *out)
{
    if (!out || !data || !is_c620_fb_id(id)) return false;
    out->angle_raw = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    out->rpm = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    out->current_raw = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    out->temp_c = data[6];
    return true;
}

/**
 * @brief 逐槽写入高低两个字节，使用无符号中间值保留负数的位模式。
 */
void Mc02Can_EncodeC620Group(const int16_t current[4], uint8_t out[8])
{
    if (!current || !out) return;
    for (unsigned i = 0; i < 4u; ++i) {
        const uint16_t v = (uint16_t)current[i];
        out[i * 2u] = (uint8_t)(v >> 8);
        out[i * 2u + 1u] = (uint8_t)(v & 0xffu);
    }
}

/**
 * @brief 把已知反馈 ID 映射为从零起算的数组下标，其他帧由调用者按未知设备处理。
 */
int Mc02Can_Can1FrictionSlot(uint16_t id)
{
    if (id == 0x201u) return 0; /* 左摩擦轮 ID1 */
    if (id == 0x202u) return 1; /* 右摩擦轮 ID2 */
    return -1;
}

/**
 * @brief 先把临时数组清零，再填入调用方提供的有效数据，避免沿用上一帧的残值。
 */
void Mc02Can_BuildCan1FrictionFrames(const int16_t friction[2], uint8_t grp200[8])
{
    int16_t f[4] = {0, 0, 0, 0};
    if (friction) { f[0] = friction[0]; f[1] = friction[1]; } /* 槽1左、槽2右，槽3/4零 */
    Mc02Can_EncodeC620Group(f, grp200);
}

/**
 * @brief 为两个输出分别准备临时数组，可选输入缺失时保留该组零值。
 */
void Mc02Can_BuildCan1Frames(const int16_t wheels[4], const int16_t friction[2],
                             uint8_t grp200[8], uint8_t grp1ff[8])
{
    int16_t w[4] = {0, 0, 0, 0};
    int16_t f[4] = {0, 0, 0, 0};
    if (wheels) for (unsigned i = 0; i < 4u; ++i) w[i] = wheels[i];
    if (friction) { f[0] = friction[0]; f[1] = friction[1]; }
    Mc02Can_EncodeC620Group(w, grp200);
    Mc02Can_EncodeC620Group(f, grp1ff);
}

/**
 * @brief 使用独立输出缓冲保存设备组的编码结果，两个结果均由调用方持有。
 */
void Mc02Can_BuildCan2Frames(const int16_t gantry[3], int16_t lock_cmd,
                             int16_t pitch_cmd, uint8_t grp200[8], uint8_t grp1ff[8])
{
    int16_t g[4] = {0, 0, 0, 0};
    if (gantry) for (unsigned i = 0; i < 3u; ++i) g[i] = gantry[i];
    Mc02Can_EncodeC620Group(g, grp200);
    int16_t aux[4] = {lock_cmd, 0, 0, pitch_cmd}; /* 0x1FF: 槽1 自锁 ID5, 槽4 Pitch GM6020 ID4 */
    Mc02Can_EncodeC620Group(aux, grp1ff);
}

/**
 * @brief 先检查输入与归一化范围，再量化并写出整帧，失败路径不触碰输出缓冲区。
 */
bool Mc02Can_EncodeDamiaoMIT(float position_rad, float velocity_radps, float kp, float kd,
                             float torque_nm, float pmax, float vmax, float tmax,
                             uint8_t out[8])
{
    if (!out || !isfinite(position_rad) || !isfinite(velocity_radps) ||
        !isfinite(kp) || !isfinite(kd) || !isfinite(torque_nm) ||
        !(pmax > 0.0f) || !(vmax > 0.0f) || !(tmax > 0.0f) ||
        kp < 0.0f || kp > 500.0f || kd < 0.0f || kd > 5.0f) return false;
    const float pn = position_rad / pmax;
    const float vn = velocity_radps / vmax;
    const float tn = torque_nm / tmax;
    if (pn < -1.0f || pn > 1.0f || vn < -1.0f || vn > 1.0f || tn < -1.0f || tn > 1.0f)
        return false;
    const unsigned p = (unsigned)((pn + 1.0f) * 0.5f * 65535.0f + 0.5f) & 0xffffu;
    const unsigned v = (unsigned)((vn + 1.0f) * 0.5f * 4095.0f + 0.5f) & 0xfffu;
    const unsigned kr = (unsigned)(kp / 500.0f * 4095.0f + 0.5f) & 0xfffu;
    const unsigned dr = (unsigned)(kd / 5.0f * 4095.0f + 0.5f) & 0xfffu;
    const unsigned t = (unsigned)((tn + 1.0f) * 0.5f * 4095.0f + 0.5f) & 0xfffu;
    out[0] = (uint8_t)(p >> 8); out[1] = (uint8_t)p;
    out[2] = (uint8_t)(v >> 4);
    out[3] = (uint8_t)(((v & 0x0fu) << 4) | ((kr >> 8) & 0x0fu));
    out[4] = (uint8_t)kr;
    out[5] = (uint8_t)(dr >> 4);
    out[6] = (uint8_t)(((dr & 0x0fu) << 4) | ((t >> 8) & 0x0fu));
    out[7] = (uint8_t)t;
    return true;
}

/**
 * @brief 以设备号查配置，再调用同一编码函数，使用各型号独立的速度和力矩量程。
 */
bool Mc02Can_EncodeDamiaoMITDevice(uint8_t dev, float position_rad, float velocity_radps,
                                   float kp, float kd, float torque_nm, uint8_t out[8])
{
    if (!(BIT(dev) & MC02_CAN3_MOTION_DEV_MASK)) return false;
    float pmax, vmax, tmax;
    if (!Mc02Can_DamiaoRange(dev, &pmax, &vmax, &tmax)) return false;
    return Mc02Can_EncodeDamiaoMIT(position_rad, velocity_radps, kp, kd, torque_nm,
                                   pmax, vmax, tmax, out);
}

/**
 * @brief 按离散反馈 ID 查找设备槽号，避免以连续 ID 推算有空缺的设备位置。
 */
int Mc02Can_Can2FeedbackSlot(uint16_t id)
{
    switch (id) {
    case MC02_CAN2_FB_GANTRY_LEFT_ID:  return 0;
    case MC02_CAN2_FB_GANTRY_RIGHT_ID: return 1;
    case MC02_CAN2_FB_GANTRY_UP_ID:    return 2;
    case MC02_CAN2_FB_LOCK_ID:         return 3;
    case MC02_CAN2_FB_PITCH_ID:        return 4;
    default: return -1;
    }
}

/**
 * @brief 先验证设备与寄存器，再写四字节读取载荷，失败不会留下部分请求。
 */
bool Mc02Can_EncodeDamiaoRead(uint8_t dev, uint8_t rid, uint8_t out[4])
{
    if (!out || dev < MC02_CAN3_DEV_FIRST || dev > 8u ||
        !(BIT(dev) & MC02_CAN3_READ_DEV_MASK) || !Mc02Can_RidAllowedRead(rid))
        return false;
    out[0] = dev; out[1] = 0x00u; out[2] = MC02_CAN3_READ_MAGIC; out[3] = rid;
    return true;
}

/**
 * @brief 将无符号反馈原始码的两个端点线性映射到负满量程和正满量程。
 */
static float decode_signed(unsigned raw, unsigned full, float scale)
{
    return ((2.0f * (float)raw - (float)full) / (float)full) * scale;
}

/**
 * @brief 先核对设备量程，再拆分 16 位位置、12 位速度和 12 位力矩，保留原始码供诊断对照。
 */
bool Mc02Can_DecodeDamiaoFeedback(const uint8_t data[8], Mc02DamiaoFeedback *out)
{
    if (!data || !out) return false;
    const uint8_t dev = (uint8_t)(data[0] & 0x0fu);
    float pmax, vmax, tmax;
    if (!Mc02Can_DamiaoRange(dev, &pmax, &vmax, &tmax)) return false;
    const unsigned pos = ((unsigned)data[1] << 8) | data[2];
    const unsigned vel = ((unsigned)data[3] << 4) | (data[4] >> 4);
    const unsigned tq = ((unsigned)(data[4] & 0x0fu) << 8) | data[5];
    out->device = dev;
    out->status = (uint8_t)(data[0] >> 4);
    out->mos_temp = data[6];
    out->rotor_temp = data[7];
    out->pos_raw = (uint16_t)pos;
    out->vel_raw = (uint16_t)vel;
    out->torque_raw = (uint16_t)tq;
    out->position_rad = decode_signed(pos, 65535u, pmax);
    out->velocity_radps = decode_signed(vel, 4095u, vmax);
    out->torque_nm = decode_signed(tq, 4095u, tmax);
    return true;
}
