#include "yz_port.h"
#include <math.h>
#include <string.h>

bool yz_bind(YzDevices *devices, const YzConfig *cfg, CAN_HandleTypeDef *can1,
             CAN_HandleTypeDef *can2)
{
    if (!devices || !can1 || !can2 || can1 == can2 || !yz_can_validate(cfg)) return false;
    CAN_HandleTypeDef *const bus[] = {NULL, can1, can2};
    YzDevices dev = {0};
    if (cfg->groups & YZ_WHEELS) {
        for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
            const YzMotor w = cfg->wheel[i];
            M3508_InitTypeDef init = {.CAN = bus[w.bus], .MotorID = w.id};
            if (M3508_Init(&dev.wheel[i], &init) != HAL_OK) return false;
        }
    }
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        if (cfg->groups & YZ_TRACKS) {
            const YzDm *d = &cfg->track[i];
            DMJ4310_InitTypeDef init = {.CAN = bus[d->motor.bus], .MotorID = d->motor.id,
                .MasterID = d->master_id, .ControlMode = cfg->dm.track_mode};
            if (DMJ4310_Init(&dev.track[i], &init) != HAL_OK) return false;
        }
        if (cfg->groups & YZ_LEGS) {
            const YzDm *d = &cfg->leg[i].dm;
            DMJ4340_InitTypeDef init = {.CAN = bus[d->motor.bus], .MotorID = d->motor.id,
                .MasterID = d->master_id, .ControlMode = cfg->dm.leg_mode};
            if (DMJ4340_Init(&dev.leg[i], &init) != HAL_OK) return false;
        }
    }
    *devices = dev;
    return true;
}

/* 复用现有驱动给出的 ID 和组内字节偏移，避免按轮位猜测电调 ID。 */
bool yz_wheel_frames(YzPreview *plan, const YzDevices *dev, const YzConfig *cfg,
                     const int16_t current[WHEEL_COUNT])
{
    if (!plan || !dev || !cfg || !current || plan->count) return false;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const M3508_HandleTypeDef *w = &dev->wheel[i];
        const uint8_t bus = cfg->wheel[i].bus;
        if (!w->CAN || w->MotorID != cfg->wheel[i].id || w->CommandOffset > 6) return false;
        unsigned j = 0;
        for (; j < plan->count; ++j)
            if (plan->frame[j].bus == bus && plan->frame[j].id == w->CommandID) break;
        if (j == plan->count)
            plan->frame[plan->count++] = (YzFrame){.bus = bus, .id = w->CommandID, .dlc = 8};
        uint16_t raw = (uint16_t)current[i];
        plan->frame[j].data[w->CommandOffset] = (uint8_t)(raw >> 8);
        plan->frame[j].data[w->CommandOffset + 1u] = (uint8_t)raw;
    }
    return true;
}

bool yz_dm_header(YzFrame *f, const YzDevices *dev, const YzConfig *cfg, unsigned i, bool leg)
{
    if (!f || !dev || !cfg || i >= YZ_SIDES) return false;
    const YzDm *d = leg ? &cfg->leg[i].dm : &cfg->track[i];
    const DM_ControlModeTypeDef mode = leg ? cfg->dm.leg_mode : cfg->dm.track_mode;
    const uint16_t id = DM_CommandID(mode, d->motor.id);
    if (id > 0x7ffu) return false;
    if (leg) {
        const DMJ4340_HandleTypeDef *h = &dev->leg[i];
        if (!h->CAN || h->MotorID != d->motor.id || h->FeedbackID != d->master_id ||
            h->ControlMode != mode || h->CommandID != id) return false;
    } else {
        const DMJ4310_HandleTypeDef *h = &dev->track[i];
        if (!h->CAN || h->MotorID != d->motor.id || h->FeedbackID != d->master_id ||
            h->ControlMode != mode || h->CommandID != id) return false;
    }
    *f = (YzFrame){.bus = d->motor.bus, .id = id, .dlc = 8};
    return true;
}

static bool track_frame(YzFrame *f, const YzChassis *c, unsigned i)
{
    const float v = c->out.track_radps[i];
    const float limit = c->cfg.max_track_radps;
    if (!isfinite(v) || fabsf(v) > limit) return false;
    if (c->cfg.dm.track_mode == DM_MODE_VELOCITY) {
        f->dlc = 4;
        memcpy(f->data, &v, 4);
        return true;
    }
    if (c->cfg.dm.track_mode != DM_MODE_MIT) return false;
    const DM_MITRangeTypeDef *r = &c->cfg.track[i].range;
    /* 有符号值向下截断。给负限速留出一格，避免解码后越界。 */
    const float bin = 2.0f * r->VelocityMaxRadps / 4095.0f;
    DM_MITCommandTypeDef cmd = {.VelocityRadps = fmaxf(v, -limit + bin),
                                .Kd = c->cfg.dm.track_kd};
    if (!DM_EncodeMIT(r, &cmd, f->data)) return false;
    /* 12 位双极量没有精确的 0。只对零速履带选相反的两个中央码，
     * 使速度与前馈的量化误差部分抵消，并按实际控制周期平衡累计偏差。
     * 重复预览同一周期不推进相位。 */
    if (v == 0) {
        const unsigned vel = c->out.neutral_ms[i] < 0 ? 2048 : 2047;
        const unsigned tq = 4095 - vel;
        f->data[2] = (uint8_t)(vel >> 4);
        f->data[3] = (uint8_t)(vel << 4);  /* 速度控制的 Kp 为零 */
        f->data[6] = (uint8_t)((f->data[6] & 0xf0u) | (tq >> 8));
        f->data[7] = (uint8_t)tq;
    }
    return true;
}

static bool leg_frame(YzFrame *f, const YzChassis *c, unsigned i)
{
    const float pos = c->out.leg_rad[i];
    if (!isfinite(pos)) return false;
    if (c->cfg.dm.leg_mode == DM_MODE_POSITION_VELOCITY) {
        memcpy(f->data, &pos, 4);
        memcpy(f->data + 4, &c->cfg.leg_rate_radps, 4);
        return true;
    }
    if (c->cfg.dm.leg_mode != DM_MODE_MIT) return false;
    const YzLeg *l = &c->cfg.leg[i];
    const float a = l->zero_rad + l->dm.motor.sign * l->min_rad;
    const float b = l->zero_rad + l->dm.motor.sign * l->max_rad;
    const float lo = fminf(a, b), hi = fmaxf(a, b);
    if (pos < lo || pos > hi) return false;
    /* 两侧机械限位各内缩一个码。速度字段是速度目标，位置斜坡已在 legs 中生成。 */
    const float bin = 2.0f * l->dm.range.PositionMaxRad / 65535.0f;
    DM_MITCommandTypeDef cmd = {.PositionRad = fminf(hi - bin, fmaxf(lo + bin, pos)),
                                .Kp = c->cfg.dm.leg_kp, .Kd = c->cfg.dm.leg_kd};
    return DM_EncodeMIT(&l->dm.range, &cmd, f->data);
}

bool yz_preview(YzPreview *view, const YzDevices *dev, const YzChassis *c)
{
    if (!view) return false;
    *view = (YzPreview){0};
    if (!dev || !c || c->state != YZ_RUNNING || !c->out.active ||
        (c->out.active & ~c->cfg.groups)) return false;
    YzPreview plan = {.serial_master_zero = c->cfg.dm.serial_master_zero};
    const YzOutput *out = &c->out;
    if ((out->active & YZ_WHEELS) &&
        !yz_wheel_frames(&plan, dev, &c->cfg, out->current)) return false;
    /* C 板使用小端 IEEE754，和既有达妙驱动相同。 */
    _Static_assert(sizeof(float) == 4, "DM payload requires float32");
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        if (out->active & YZ_TRACKS) {
            YzFrame *f = &plan.frame[plan.count++];
            if (!yz_dm_header(f, dev, &c->cfg, i, false) || !track_frame(f, c, i)) return false;
        }
        if (out->active & YZ_LEGS) {
            YzFrame *f = &plan.frame[plan.count++];
            if (!yz_dm_header(f, dev, &c->cfg, i, true) || !leg_frame(f, c, i)) return false;
        }
    }
    *view = plan;
    return true;
}
