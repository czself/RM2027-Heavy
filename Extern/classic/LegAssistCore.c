#include "LegAssistCore.h"
#include <math.h>
#include <string.h>

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

const char *lp_state_name(uint8_t st)
{
    static const char *const n[] = {"IDLE","PRECHECK","ENABLE","PRELOAD","HOME","EXTEND","HOLD",
                                    "LOWER","UNLOAD","DISABLING","DONE","FAULT"};
    return st <= LP_ST_FAULT ? n[st] : "?";
}
const char *lp_fault_name(uint8_t f)
{
    static const char *const n[] = {"NONE","FEEDBACK","TEMP","TORQUE","SKEW","STALL",
                                    "LIMIT","ESTOP","ATTITUDE","DISABLE","CONFIG","STATUS"};
    return f <= LP_FAULT_STATUS ? n[f] : "?";
}

float lp_gear_deg(uint8_t idx)
{
    static const float degs[LP_GEAR_COUNT] = {1.0f, 3.0f, 5.0f, 10.0f, 15.0f, 20.0f, 32.0f, 40.0f};
    return idx < LP_GEAR_COUNT ? degs[idx] : 0.0f;
}

float lp_raw_to_x(uint8_t side, uint16_t raw)
{
    /* side 0=左ID4（raw增大=伸腿）；1=右ID3（raw减小=伸腿） */
    if (side == 0u) return ((float)raw - (float)LP_LEFT_HOME_RAW) / LP_COUNTS_PER_RAD;
    return ((float)LP_RIGHT_HOME_RAW - (float)raw) / LP_COUNTS_PER_RAD;
}

uint16_t lp_x_to_raw(uint8_t side, float x_rad)
{
    float raw = (side == 0u) ? ((float)LP_LEFT_HOME_RAW + x_rad * LP_COUNTS_PER_RAD)
                             : ((float)LP_RIGHT_HOME_RAW - x_rad * LP_COUNTS_PER_RAD);
    if (raw < 0.0f) raw = 0.0f;
    if (raw > 65535.0f) raw = 65535.0f;
    return (uint16_t)lroundf(raw);
}

/* 与 Mc02Can_EncodeDamiaoMIT 相同 12 位 t_ff 量化（kp/kd=0，TMAX=28） */
static uint32_t tq_raw12(float tq_nm)
{
    const float tn = clampf(tq_nm / 28.0f, -1.0f, 1.0f);
    return (uint32_t)((tn + 1.0f) * 0.5f * 4095.0f + 0.5f) & 0xfffu;
}
float lp_quantize_torque_nm(float tq_nm)
{
    const unsigned raw = tq_raw12(tq_nm);
    return ((2.0f * (float)raw / 4095.0f) - 1.0f) * 28.0f;
}

bool lp_active(const LpCore *c)
{
    return c->state >= LP_ST_PRELOAD && c->state <= LP_ST_UNLOAD;
}

/* TASK-025 拟合前馈：2026-12-22 五轮四轮驻车成功记录 5°分箱中位、三次多项式（x 度）
 * extend_up_seed / lower_down_seed，0..40°；>40°按40°端点前馈，负角按0°。 */
static const float LP_FF_EXT_L[4] = {15.79736364f, 0.01181310f, -0.01283307f, 0.00018815f};
static const float LP_FF_EXT_R[4] = {5.84630808f, -0.40845366f, 0.01059218f, -0.00008902f};
static const float LP_FF_LOW_L[4] = {13.05655303f, -0.47500278f, 0.01097212f, -0.00012104f};
static const float LP_FF_LOW_R[4] = {3.32437374f, -0.47852217f, 0.01739758f, -0.00019778f};
float lp_feedforward_nm(uint8_t side, bool lower, float x_rad)
{
    float xd = x_rad * LP_RAD2DEG;
    if (xd < 0.0f) xd = 0.0f;
    if (xd > 40.0f) xd = 40.0f;
    const float *c = (side == 0u)
        ? (lower ? LP_FF_LOW_L : LP_FF_EXT_L)
        : (lower ? LP_FF_LOW_R : LP_FF_EXT_R);
    return ((c[3] * xd + c[2]) * xd + c[1]) * xd + c[0];
}
void lp_set_feedforward(LpCore *c, bool on) { c->feedforward_enable = on; }

/** @brief 保存抬腿保持状态，HOLD 阶段据此决定继续承托还是开始回落。 */
void lp_set_hold_requested(LpCore *c, bool on) { c->hold_requested = on; }

/** @brief 回落中收到新的抬腿请求时，从当前实测位置无缝切回伸腿轨迹。 */
bool lp_resume_raise(LpCore *c, uint32_t now_us)
{
    if (c == NULL || (c->state != LP_ST_LOWER && c->state != LP_ST_UNLOAD)) return false;
    if (!c->leg[0].valid || !c->leg[1].valid) return false;
    const float current = 0.5f * (c->leg[0].x_rad + c->leg[1].x_rad);
    c->hold_requested = true;
    c->state = LP_ST_EXTEND;
    c->state_us = now_us;
    c->x_ref = current;
    c->v_ref = 0.0f;
    c->settle_us = 0.0f;
    c->no_progress_us[0] = c->no_progress_us[1] = 0U;
    c->high_torque_us[0] = c->high_torque_us[1] = 0U;
    c->integral[0] = c->integral[1] = 0.0f;
    c->eff_limit_nm = c->torque_limit_nm;
    return true;
}


void lp_init(LpCore *c)
{
    memset(c, 0, sizeof *c);
    c->state = LP_ST_IDLE;
    c->feedforward_enable = true;
    c->hold_requested = false;
    c->torque_limit_nm = LP_TORQUE_LIMIT_DEFAULT_NM;
    c->gear_deg = lp_gear_deg(0);
    c->x_target_rad = c->gear_deg * LP_DEG2RAD;
}

bool lp_start(LpCore *c, uint8_t gear_idx, float torque_limit_nm, uint32_t now_us)
{
    if (!(c->state == LP_ST_IDLE || c->state == LP_ST_DONE)) return false;
    if (gear_idx >= LP_GEAR_COUNT) return false;
    if (!(torque_limit_nm >= LP_TORQUE_LIMIT_MIN_NM && torque_limit_nm <= LP_TORQUE_LIMIT_MAX_NM))
        return false;
    c->fault = LP_FAULT_NONE;
    c->end_reason = LP_END_NONE;
    c->hold_requested = true;
    c->gear_idx = gear_idx;
    c->gear_deg = lp_gear_deg(gear_idx);
    c->x_target_rad = c->gear_deg * LP_DEG2RAD;
    if (c->x_target_rad > LP_X_MAX_RAD) return false;
    c->torque_limit_nm = torque_limit_nm;
    c->eff_limit_nm = 0.0f;
    c->x_ref = 0.0f; c->v_ref = 0.0f; c->lower_target = 0.0f;
    c->state = LP_ST_PRECHECK; c->state_us = now_us; c->last_tick_us = now_us;
    c->preload_us = c->hold_us = c->settle_us = c->unload_us = 0.0f;
    for (unsigned i = 0; i < LP_AXES; ++i) {
        c->leg[i].valid = false;
        c->start_x[i] = c->x_peak[i] = c->v_peak[i] = c->torque_peak[i] = 0.0f;
        c->end_error_rad[i] = 0.0f;
        c->torque_cmd[i] = 0.0f; c->integral[i] = 0.0f; c->torque_cmd_q[i] = tq_raw12(0.0f);
        c->no_progress_us[i] = 0; c->high_torque_us[i] = 0;
        c->disabled_ack[i] = false;
    }
    c->disable_sent_mask = 0; c->disable_sent_us = 0;
    c->disable_sent_at[0] = c->disable_sent_at[1] = 0;
    return true;
}

void lp_feedback(LpCore *c, uint8_t side, uint16_t raw, float vel_radps, float torque_nm,
                 uint8_t status, uint8_t temp_mos, uint8_t temp_rotor,
                 uint32_t rx_us, uint32_t now_us)
{
    (void)now_us;
    if (side >= LP_AXES) return;
    LpLeg *l = &c->leg[side];
    l->raw = raw;
    l->pos_rad = ((2.0f * (float)raw / 65535.0f) - 1.0f) * LP_PMAX_RAD;
    l->x_rad = lp_raw_to_x(side, raw);
    l->vel_radps = vel_radps;
    l->torque_nm = torque_nm; /* 伸腿正向力矩 */
    l->status = status; l->tmos = temp_mos; l->trotor = temp_rotor;
    l->valid = true; l->last_fb_us = rx_us;
    /* 逐侧失能确认：该侧 0xFD 已提交成功后收到的新鲜 status=0 反馈（另一侧发送完成先后不影响） */
    if ((c->state == LP_ST_DISABLING || c->state == LP_ST_FAULT) &&
        (c->disable_sent_mask & (1u << side)) && c->disable_sent_at[side] != 0u &&
        (int32_t)(rx_us - c->disable_sent_at[side]) >= 0 && status == 0u) {
        c->disabled_ack[side] = true;
    }
}

void lp_set_attitude(LpCore *c, bool valid, float roll_rad, float pitch_rad)
{
    c->attitude_valid = valid; c->roll_rad = roll_rad; c->pitch_rad = pitch_rad;
}

static void set_fault(LpCore *c, uint8_t fault, uint32_t now_us)
{
    c->state = LP_ST_FAULT; c->fault = fault; c->end_reason = LP_END_FAULT;
    c->state_us = now_us; c->eff_limit_nm = 0.0f;
    c->disable_sent_mask = 0; c->disable_sent_us = 0; c->disable_sent_at[0] = c->disable_sent_at[1] = 0;
    c->disabled_ack[0] = c->disabled_ack[1] = false;
    for (unsigned i = 0; i < LP_AXES; ++i) {
        c->torque_cmd[i] = 0.0f; c->torque_cmd_q[i] = tq_raw12(0.0f);
        c->integral[i] = 0.0f;
    }
}

static void begin_lower(LpCore *c, uint8_t reason, uint32_t now_us)
{
    c->end_reason = reason;
    c->state = LP_ST_LOWER; c->state_us = now_us;
    c->v_ref = 0.0f; c->settle_us = 0.0f;
    c->lower_noprog_us[0] = c->lower_noprog_us[1] = 0u;
    const float x_start_common = 0.5f * (c->start_x[0] + c->start_x[1]);
    c->lower_target = (c->x_ref > 0.0f) ? 0.0f : x_start_common;
}

void lp_on_enabled(LpCore *c, uint32_t now_us)
{
    if (c->state != LP_ST_ENABLE) return;
    c->state = LP_ST_PRELOAD; c->state_us = now_us;
    c->v_ref = 0.0f;
    for (unsigned i = 0; i < LP_AXES; ++i) { c->integral[i] = 0.0f; c->torque_cmd[i] = 0.0f; }
}

void lp_set_disable_sent(LpCore *c, uint8_t mask, uint32_t now_us)
{
    for (unsigned i = 0; i < LP_AXES; ++i) {
        if ((mask & (1u << i)) && !(c->disable_sent_mask & (1u << i)))
            c->disable_sent_at[i] = now_us ? now_us : 1u;
    }
    c->disable_sent_mask |= mask;
    if (c->disable_sent_mask == 3u && c->disable_sent_us == 0u) c->disable_sent_us = now_us;
}

void lp_request_stop(LpCore *c, uint32_t now_us)
{
    if (c->state == LP_ST_PRECHECK) {
        c->state = LP_ST_IDLE; c->state_us = now_us; c->end_reason = LP_END_STOPPED;
        c->torque_cmd[0] = c->torque_cmd[1] = 0.0f;
    } else if (c->state == LP_ST_ENABLE) {
        /* ENABLE阶段可能部分使能帧已发出：必须走失能确认而不是直接回IDLE */
        c->state = LP_ST_DISABLING; c->state_us = now_us; c->end_reason = LP_END_STOPPED;
        c->torque_cmd[0] = c->torque_cmd[1] = 0.0f;
        c->disable_sent_mask = 0; c->disable_sent_us = 0;
        c->disable_sent_at[0] = c->disable_sent_at[1] = 0;
        c->disabled_ack[0] = c->disabled_ack[1] = false;
    } else if (c->state == LP_ST_PRELOAD || c->state == LP_ST_HOME ||
               c->state == LP_ST_EXTEND || c->state == LP_ST_HOLD) {
        begin_lower(c, LP_END_STOPPED, now_us);
    }
}

void lp_request_estop(LpCore *c, uint32_t now_us)
{
    if (c->state != LP_ST_IDLE && c->state != LP_ST_DONE && c->state != LP_ST_FAULT)
        set_fault(c, LP_FAULT_ESTOP, now_us);
}

bool lp_reset_fault(LpCore *c, uint32_t now_us)
{
    if (c->state != LP_ST_FAULT) return false;
    c->state = LP_ST_IDLE; c->fault = LP_FAULT_NONE; c->end_reason = LP_END_NONE;
    c->state_us = now_us; c->eff_limit_nm = 0.0f;
    for (unsigned i = 0; i < LP_AXES; ++i) {
        c->torque_cmd[i] = 0.0f; c->integral[i] = 0.0f;
        c->disabled_ack[i] = false;
    }
    c->disable_sent_mask = 0; c->disable_sent_us = 0;
    c->disable_sent_at[0] = c->disable_sent_at[1] = 0;
    return true;
}

/* 活动状态通用保护：返回 false 表示已置故障 */
static bool active_protect(LpCore *c, uint32_t now_us)
{
    for (unsigned i = 0; i < LP_AXES; ++i) {
        const LpLeg *l = &c->leg[i];
        if (!l->valid || (uint32_t)(now_us - l->last_fb_us) > LP_FB_TIMEOUT_US) {
            set_fault(c, LP_FAULT_FEEDBACK, now_us); return false;
        }
        if (l->tmos >= LP_TEMP_FAULT_C || l->trotor >= LP_TEMP_FAULT_C) {
            set_fault(c, LP_FAULT_TEMP, now_us); return false;
        }
        /* PRELOAD 前 700ms 为使能重试宽限（可能带 D/通信超时故障码8..14，主循环周期清错+使能）；之后必须为状态1 */
        if (c->state == LP_ST_PRELOAD && (uint32_t)(now_us - c->state_us) < 700000u) {
            /* 允许 status 0 / 错误码 8..14，等待清错使能完成 */
        } else if (l->status != 1u) {
            set_fault(c, LP_FAULT_STATUS, now_us); return false;
        }
        if (l->x_rad < LP_X_MIN_RAD || l->x_rad > LP_X_MAX_RAD) {
            set_fault(c, LP_FAULT_LIMIT, now_us); return false;
        }
    }
    if (c->attitude_valid && fabsf(c->roll_rad) >= LP_SYNC_FAULT_RAD) {
        set_fault(c, LP_FAULT_ATTITUDE, now_us); return false;
    }
    return true;
}

static void move_ref(LpCore *c, float target, float vmax, float dt)
{
    const float dir = target - c->x_ref;
    float v_allow = sqrtf(2.0f * LP_ACCEL_RADPS2 * fabsf(dir));
    if (v_allow > vmax) v_allow = vmax;
    const float v_des = (dir > 0.0f) ? v_allow : ((dir < 0.0f) ? -v_allow : 0.0f);
    const float dv = LP_ACCEL_RADPS2 * dt;
    if (c->v_ref < v_des) c->v_ref = fminf(v_des, c->v_ref + dv);
    else if (c->v_ref > v_des) c->v_ref = fmaxf(v_des, c->v_ref - dv);
    c->x_ref += c->v_ref * dt;
    if ((dir > 0.0f && c->x_ref >= target) || (dir < 0.0f && c->x_ref <= target)) {
        c->x_ref = target; c->v_ref = 0.0f;
    }
}

/* 外部位置环 -> t_ff（kT/tmax 量化后校验），MIT kp=kd=0 */
static void compute_legs(LpCore *c, float eff_limit, float min_limit, float dt)
{
    for (unsigned i = 0; i < LP_AXES; ++i) {
        const LpLeg *l = &c->leg[i];
        const float ex = c->x_ref - l->x_rad;
        const float ev = c->v_ref - l->vel_radps;
        /* TASK-025 拟合前馈：PRELOAD 按预载进度渐入；回落 500ms 由伸腿曲线混到回落曲线 */
        float ff = 0.0f;
        if (c->feedforward_enable) {
            if (c->state == LP_ST_PRELOAD) {
                const float el = (float)(uint32_t)(c->last_tick_us - c->state_us);
                float frac = el / ((float)LP_PRELOAD_MS * 1000.0f);
                frac = clampf(frac, 0.0f, 1.0f);
                ff = frac * lp_feedforward_nm((uint8_t)i, false, l->x_rad);
            } else if (c->state == LP_ST_LOWER || c->state == LP_ST_UNLOAD) {
                /* TASK-031: 双8kg气弹簧改变回落负载，旧无簧回落/伸腿混合前馈在近0°产生大正向前馈阻碍回腿；
                 * 回落阶段暂不使用旧拟合前馈，由位置PD+反向限幅(6N·m)完成受控回落 */
                ff = 0.0f;
            } else if (c->state == LP_ST_HOME || c->state == LP_ST_EXTEND || c->state == LP_ST_HOLD) {
                ff = lp_feedforward_nm((uint8_t)i, false, l->x_rad);
            }
        }
        c->ff_applied[i] = ff;
        float integ = c->integral[i];
        float u_unsat = LP_KP_NM_PER_RAD * ex + LP_KD_NM_PER_RADPS * ev + integ + ff;
        const bool sat_hi = u_unsat >= eff_limit && ex > 0.0f;
        const bool sat_lo = u_unsat <= min_limit && ex < 0.0f;
        if (!sat_hi && !sat_lo) integ += LP_KI_NM_PER_RAD_S * ex * dt;
        integ = clampf(integ, min_limit, eff_limit);
        c->integral[i] = integ;
        u_unsat = LP_KP_NM_PER_RAD * ex + LP_KD_NM_PER_RADPS * ev + integ + ff;
        float u = clampf(u_unsat, min_limit, eff_limit);
        float q = lp_quantize_torque_nm(u);
        /* 量化后仍不得超过限幅（向内取整） */
        if (q > eff_limit && u > 0.0f) q = lp_quantize_torque_nm(fmaxf(0.0f, eff_limit - 0.05f));
        if (q < min_limit && u < 0.0f) q = lp_quantize_torque_nm(fminf(0.0f, min_limit + 0.05f));
        c->torque_cmd[i] = q;
        c->torque_cmd_q[i] = tq_raw12(q);
        if (l->valid) {
            if (fabsf(c->torque_cmd[i]) > c->torque_peak[i]) c->torque_peak[i] = fabsf(c->torque_cmd[i]);
            if (fabsf(l->vel_radps) > c->v_peak[i]) c->v_peak[i] = fabsf(l->vel_radps);
            if (l->x_rad > c->x_peak[i]) c->x_peak[i] = l->x_rad;
        }
    }
}

void lp_tick(LpCore *c, uint32_t now_us)
{
    uint32_t dt_us = (uint32_t)(now_us - c->last_tick_us);
    if (dt_us > 20000u) dt_us = 20000u;
    c->last_tick_us = now_us;
    const float dt = (float)dt_us * 1e-6f;
    c->ticks++;
    c->eff_limit_nm = 0.0f;
    c->torque_cmd[0] = c->torque_cmd[1] = 0.0f;
    c->torque_cmd_q[0] = c->torque_cmd_q[1] = tq_raw12(0.0f);

    switch (c->state) {
    case LP_ST_IDLE:
    case LP_ST_DONE:
    case LP_ST_FAULT:
        return;
    case LP_ST_PRECHECK: {
        for (unsigned i = 0; i < LP_AXES; ++i) {
            const LpLeg *l = &c->leg[i];
            if (!l->valid || (uint32_t)(now_us - l->last_fb_us) > LP_FB_TIMEOUT_US) {
                if ((uint32_t)(now_us - c->state_us) > LP_PRECHECK_TIMEOUT_US)
                    set_fault(c, LP_FAULT_FEEDBACK, now_us);
                return;
            }
            if (l->tmos >= LP_TEMP_FAULT_C || l->trotor >= LP_TEMP_FAULT_C) {
                set_fault(c, LP_FAULT_TEMP, now_us); return;
            }
            /* 已使能的驱动器可直接进入预载；失能或 D(0x0D) 故障走后续清错/使能序列。 */
            if (!(l->status == 0u || l->status == 1u || l->status == 13u)) {
                set_fault(c, LP_FAULT_STATUS, now_us); return;
            }
            if (l->x_rad < LP_X_MIN_RAD || l->x_rad > LP_X_MAX_RAD) {
                set_fault(c, LP_FAULT_LIMIT, now_us); return;
            }
        }
        const float x0 = 0.5f * (c->leg[0].x_rad + c->leg[1].x_rad);
        c->start_x[0] = c->leg[0].x_rad;
        c->start_x[1] = c->leg[1].x_rad;
        c->x_ref = x0; c->v_ref = 0.0f;
        c->x_peak[0] = c->x_peak[1] = x0;
        if (c->leg[0].status == 1u && c->leg[1].status == 1u) {
            c->state = LP_ST_PRELOAD;
            c->eff_limit_nm = 0.0f;
            c->state_us = now_us;
        } else {
            c->state = LP_ST_ENABLE;
            c->state_us = now_us;
        }
        return;
    }
    case LP_ST_ENABLE:
        if ((uint32_t)(now_us - c->state_us) > LP_ENABLE_TIMEOUT_US) {
            set_fault(c, LP_FAULT_FEEDBACK, now_us); return;
        }
        for (unsigned i = 0; i < LP_AXES; ++i) {
            const LpLeg *l = &c->leg[i];
            if (l->tmos >= LP_TEMP_FAULT_C || l->trotor >= LP_TEMP_FAULT_C) {
                set_fault(c, LP_FAULT_TEMP, now_us); return;
            }
        }
        return;
    case LP_ST_PRELOAD: {
        if (!active_protect(c, now_us)) return;
        const uint32_t elapsed_us = (uint32_t)(now_us - c->state_us);
        float frac = (float)elapsed_us / ((float)LP_PRELOAD_MS * 1000.0f);
        if (frac > 1.0f) frac = 1.0f;
        c->eff_limit_nm = c->torque_limit_nm * frac;
        c->v_ref = 0.0f;
        compute_legs(c, c->eff_limit_nm, -c->eff_limit_nm, dt);
        if (elapsed_us >= LP_PRELOAD_MS * 1000u) {
            c->state = LP_ST_HOME; c->state_us = now_us;
            c->v_ref = 0.0f; c->settle_us = 0.0f;
        }
        return;
    }
    case LP_ST_HOME: {
        /* HOME：先受控低速把双腿移到 TASK-025 水平参考 x=0，稳定后再进入蹬腿档位 */
        if (!active_protect(c, now_us)) return;
        const float diff = fabsf(c->leg[0].x_rad - c->leg[1].x_rad);
        if (diff >= LP_SYNC_STOP_RAD) { begin_lower(c, LP_END_SYNC, now_us); return; }
        move_ref(c, 0.0f, LP_SPEED_RADPS, dt);
        c->eff_limit_nm = c->torque_limit_nm;
        compute_legs(c, c->eff_limit_nm, -c->eff_limit_nm, dt);
        for (unsigned i = 0; i < LP_AXES; ++i) {
            LpLeg *l = &c->leg[i];
            if (fabsf(c->torque_cmd[i]) >= LP_SAT_FRAC * c->eff_limit_nm &&
                fabsf(l->vel_radps) < LP_NOPROGRESS_VEL) {
                c->no_progress_us[i] += dt_us;
                if (c->no_progress_us[i] >= LP_NOPROGRESS_US) {
                    begin_lower(c, LP_END_NOPROGRESS, now_us); return;
                }
            } else c->no_progress_us[i] = 0;
            if (fabsf(c->torque_cmd[i]) >= LP_HIGH_TORQUE_FRAC * c->torque_limit_nm) {
                c->high_torque_us[i] += dt_us;
                if (c->high_torque_us[i] > LP_HIGH_TORQUE_MS * 1000u) {
                    set_fault(c, LP_FAULT_TORQUE, now_us); return;
                }
            }
        }
        const bool ref_done = fabsf(c->x_ref) < 1e-5f && fabsf(c->v_ref) < 1e-5f;
        bool pos_ok = ref_done;
        for (unsigned i = 0; i < LP_AXES; ++i) {
            pos_ok = pos_ok && fabsf(c->leg[i].x_rad) <= LP_SETTLE_POS_RAD &&
                     fabsf(c->leg[i].vel_radps) <= LP_SETTLE_VEL_RADPS;
        }
        if (pos_ok) {
            c->settle_us += (float)dt_us;
            if (c->settle_us >= (float)LP_SETTLE_US) {
                c->state = LP_ST_EXTEND; c->state_us = now_us;
                c->v_ref = 0.0f; c->settle_us = 0.0f;
                c->no_progress_us[0] = c->no_progress_us[1] = 0;
            }
        } else c->settle_us = 0.0f;
        return;
    }
    case LP_ST_EXTEND: {
        if (!active_protect(c, now_us)) return;
        const float diff = fabsf(c->leg[0].x_rad - c->leg[1].x_rad);
        if (diff >= LP_SYNC_FAULT_RAD) { set_fault(c, LP_FAULT_SKEW, now_us); return; }
        if (diff >= LP_SYNC_STOP_RAD) { begin_lower(c, LP_END_SYNC, now_us); return; }
        float vmax = LP_SPEED_RADPS;
        if (diff >= LP_SYNC_SLOW_RAD) {
            float f = 1.0f - (diff - LP_SYNC_SLOW_RAD) / (LP_SYNC_STOP_RAD - LP_SYNC_SLOW_RAD);
            if (f < 0.0f) f = 0.0f;
            vmax *= f;
        }
        if (c->attitude_valid && fabsf(c->roll_rad) >= LP_SYNC_STOP_RAD) vmax = 0.0f;
        move_ref(c, c->x_target_rad, vmax, dt);
        c->eff_limit_nm = c->torque_limit_nm;
        compute_legs(c, c->eff_limit_nm, -c->eff_limit_nm, dt);

        for (unsigned i = 0; i < LP_AXES; ++i) {
            LpLeg *l = &c->leg[i];
            if (fabsf(c->torque_cmd[i]) >= LP_SAT_FRAC * c->eff_limit_nm &&
                fabsf(l->vel_radps) < LP_NOPROGRESS_VEL) {
                c->no_progress_us[i] += dt_us;
                if (c->no_progress_us[i] >= LP_NOPROGRESS_US) {
                    begin_lower(c, LP_END_NOPROGRESS, now_us); return;
                }
            } else c->no_progress_us[i] = 0;
            if (fabsf(c->torque_cmd[i]) >= LP_HIGH_TORQUE_FRAC * c->torque_limit_nm) {
                c->high_torque_us[i] += dt_us;
                if (c->high_torque_us[i] > LP_HIGH_TORQUE_MS * 1000u) {
                    set_fault(c, LP_FAULT_TORQUE, now_us); return;
                }
            }
        }
        const bool ref_done = fabsf(c->x_ref - c->x_target_rad) < 1e-5f && fabsf(c->v_ref) < 1e-5f;
        bool pos_ok = ref_done;
        for (unsigned i = 0; i < LP_AXES; ++i) {
            pos_ok = pos_ok && fabsf(c->leg[i].x_rad - c->x_target_rad) <= LP_SETTLE_POS_RAD &&
                     fabsf(c->leg[i].vel_radps) <= LP_SETTLE_VEL_RADPS;
        }
        if (pos_ok) {
            c->settle_us += (float)dt_us;
            if (c->settle_us >= (float)LP_SETTLE_US) {
                c->state = LP_ST_HOLD; c->state_us = now_us; c->hold_us = 0.0f;
            }
        } else c->settle_us = 0.0f;
        return;
    }
    case LP_ST_HOLD: {
        if (!active_protect(c, now_us)) return;
        const float diff = fabsf(c->leg[0].x_rad - c->leg[1].x_rad);
        if (diff >= LP_SYNC_FAULT_RAD) { set_fault(c, LP_FAULT_SKEW, now_us); return; }
        if (diff >= LP_SYNC_STOP_RAD) { begin_lower(c, LP_END_SYNC, now_us); return; }
        c->x_ref = c->x_target_rad; c->v_ref = 0.0f;
        c->eff_limit_nm = c->torque_limit_nm;
        compute_legs(c, c->eff_limit_nm, -c->eff_limit_nm, dt);
        for (unsigned i = 0; i < LP_AXES; ++i) {
            if (fabsf(c->torque_cmd[i]) >= LP_HIGH_TORQUE_FRAC * c->torque_limit_nm) {
                c->high_torque_us[i] += dt_us;
                if (c->high_torque_us[i] > LP_HIGH_TORQUE_MS * 1000u) {
                    set_fault(c, LP_FAULT_TORQUE, now_us); return;
                }
            }
        }
        if (!c->hold_requested) begin_lower(c, LP_END_STOPPED, now_us);
        return;
    }
    case LP_ST_LOWER: {
        if (!active_protect(c, now_us)) return;
        const float diff = fabsf(c->leg[0].x_rad - c->leg[1].x_rad);
        if (diff >= LP_SYNC_FAULT_RAD) { set_fault(c, LP_FAULT_SKEW, now_us); return; }
        move_ref(c, c->lower_target, LP_LOWER_SPEED_RADPS, dt);
        c->eff_limit_nm = c->torque_limit_nm;
        const float lower_rev = fminf(c->eff_limit_nm, LP_LOWER_REVERSE_MAX_NM);
        c->lower_min_limit_nm = -lower_rev;
        compute_legs(c, c->eff_limit_nm, -lower_rev, dt);
        const bool ref_done = fabsf(c->x_ref - c->lower_target) < 1e-5f && fabsf(c->v_ref) < 1e-5f;
        /* 每腿独立回落无进展：跟踪误差>阈值且速度<阈值持续800ms，覆盖双腿/单腿/参考归零后残留 */
        for (unsigned i = 0; i < LP_AXES; ++i) {
            const float follow_err = fabsf(c->leg[i].x_rad - c->x_ref);
            const float target_err = fabsf(c->leg[i].x_rad - c->lower_target);
            const bool still_needed = !ref_done || target_err > LP_SETTLE_POS_RAD;
            if (still_needed && follow_err > LP_LOWER_NOPROG_POS_RAD &&
                fabsf(c->leg[i].vel_radps) < LP_NOPROGRESS_VEL) {
                c->lower_noprog_us[i] += dt_us;
                if (c->lower_noprog_us[i] >= LP_NOPROGRESS_US) { set_fault(c, LP_FAULT_STALL, now_us); return; }
            } else c->lower_noprog_us[i] = 0u;
        }
        bool pos_ok = ref_done;
        for (unsigned i = 0; i < LP_AXES; ++i) {
            pos_ok = pos_ok && fabsf(c->leg[i].x_rad - c->lower_target) <= LP_SETTLE_POS_RAD &&
                     fabsf(c->leg[i].vel_radps) <= LP_SETTLE_VEL_RADPS;
        }
        if (pos_ok) {
            c->settle_us += (float)dt_us;
            if (c->settle_us >= (float)LP_SETTLE_US) {
                for (unsigned i = 0; i < LP_AXES; ++i)
                    c->end_error_rad[i] = c->leg[i].x_rad - c->lower_target;
                c->state = LP_ST_UNLOAD; c->state_us = now_us;
                c->unload_us = 0.0f; c->settle_us = 0.0f;
            }
        } else c->settle_us = 0.0f;
        if ((uint32_t)(now_us - c->state_us) > 15000000u) {
            set_fault(c, LP_FAULT_STALL, now_us);
        }
        return;
    }
    case LP_ST_UNLOAD: {
        if (!active_protect(c, now_us)) return;
        const float elapsed = (float)(now_us - c->state_us);
        float frac = 1.0f - elapsed / (float)(LP_UNLOAD_MS * 1000u);
        if (frac < 0.0f) frac = 0.0f;
        c->eff_limit_nm = c->torque_limit_nm * frac;
        c->v_ref = 0.0f;
        const float min_lim = -fminf(c->eff_limit_nm, LP_LOWER_REVERSE_MAX_NM);
        compute_legs(c, c->eff_limit_nm, min_lim, dt);
        if (elapsed >= (float)(LP_UNLOAD_MS * 1000u)) {
            c->state = LP_ST_DISABLING; c->state_us = now_us;
            c->disable_sent_mask = 0; c->disable_sent_us = 0;
            c->disable_sent_at[0] = c->disable_sent_at[1] = 0;
            c->disabled_ack[0] = c->disabled_ack[1] = false;
            c->torque_cmd[0] = c->torque_cmd[1] = 0.0f;
        }
        return;
    }
    case LP_ST_DISABLING:
        if (c->disable_sent_mask == 3u && c->disabled_ack[0] && c->disabled_ack[1]) {
            c->state = LP_ST_DONE; c->state_us = now_us;
        } else if ((uint32_t)(now_us - c->state_us) > LP_DISABLE_TIMEOUT_US) {
            set_fault(c, LP_FAULT_DISABLE, now_us);
        }
        return;
    default:
        return;
    }
}
