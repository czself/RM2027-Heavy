#include "yz_can.h"
#include <math.h>
#include <stddef.h>

/* 可共享的地址仅限同组 C620 命令和单独核验的一问一答 0 号反馈。 */
typedef struct { uint8_t bus; uint16_t id; bool shared; } Address;

static bool reserve(Address *used, unsigned *count, uint8_t bus, uint16_t id, bool shared)
{
    if (id > 0x7ffu) return false;
    for (unsigned i = 0; i < *count; ++i) {
        if (used[i].bus == bus && used[i].id == id)
            return shared && used[i].shared;
    }
    used[(*count)++] = (Address){bus, id, shared};
    return true;
}

static bool valid_motor(YzMotor m)
{
    return (m.bus == 1 || m.bus == 2) && (m.sign == 1 || m.sign == -1) && m.id != 0;
}

static bool valid_dm(const YzDm *d, DM_ControlModeTypeDef mode, bool serial,
                     Address *used, unsigned *n)
{
    const YzMotor m = d->motor;
    const DM_MITRangeTypeDef r = d->range;
    /* 反馈低四位为设备号。0 从不与合法的电机命令号重合。 */
    return valid_motor(m) && m.id <= 15 && d->master_id < 0x7ffu &&
           (!serial || (mode == DM_MODE_MIT && d->master_id == 0)) &&
           isfinite(r.PositionMaxRad) && r.PositionMaxRad > 0 &&
           isfinite(r.VelocityMaxRadps) && r.VelocityMaxRadps > 0 &&
           isfinite(r.TorqueMaxNm) && r.TorqueMaxNm > 0 &&
           reserve(used, n, m.bus, d->master_id, serial) &&
           reserve(used, n, m.bus, DM_CommandID(mode, m.id), false);
}

/* 与 DM_EncodeMIT 的截断顺序一致。正数也可能编码为零。 */
static bool valid_gain(float gain, float full)
{
    return gain > 0 && gain <= full && gain * 4095.0f / full >= 1.0f;
}

bool yz_can_validate(const YzConfig *cfg)
{
    if (!cfg || cfg->groups == 0 || (cfg->groups & ~YZ_ALL)) return false;
    const YzDmControl d = cfg->dm;
    if ((cfg->groups & YZ_TRACKS) && d.track_mode != DM_MODE_VELOCITY &&
        (d.track_mode != DM_MODE_MIT || !valid_gain(d.track_kd, 5))) return false;
    if ((cfg->groups & YZ_LEGS) && d.leg_mode != DM_MODE_POSITION_VELOCITY &&
        (d.leg_mode != DM_MODE_MIT || !valid_gain(d.leg_kp, 500) ||
         !valid_gain(d.leg_kd, 5))) return false;
    Address used[2 * (WHEEL_COUNT + 2 * YZ_SIDES)];
    unsigned count = 0;
    if (cfg->groups & YZ_WHEELS) {
        for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
            const YzMotor w = cfg->wheel[i];
            if (!valid_motor(w) || w.id > 8 ||
                !reserve(used, &count, w.bus, 0x200u + w.id, false) ||
                !reserve(used, &count, w.bus, w.id <= 4 ? 0x200u : 0x1ffu, true))
                return false;
        }
    }
    /* 不同模式的达妙即使命令 ID 不同，设备本身的 ID 也不能重复。 */
    YzMotor dm[2 * YZ_SIDES];
    unsigned n = 0;
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        if (cfg->groups & YZ_TRACKS) {
            if (!valid_dm(&cfg->track[i], d.track_mode, d.serial_master_zero, used, &count))
                return false;
            dm[n++] = cfg->track[i].motor;
        }
        if (cfg->groups & YZ_LEGS) {
            if (!valid_dm(&cfg->leg[i].dm, d.leg_mode, d.serial_master_zero, used, &count))
                return false;
            dm[n++] = cfg->leg[i].dm.motor;
        }
    }
    for (unsigned i = 0; i < n; ++i)
        for (unsigned j = 0; j < i; ++j)
            if (dm[i].bus == dm[j].bus && dm[i].id == dm[j].id) return false;
    return true;
}

static bool matches(const YzDm *d, const YzFrame *f)
{
    return f->bus == d->motor.bus && f->id == d->master_id &&
           (f->data[0] & 15u) == d->motor.id;
}

uint8_t yz_observed_dm(const YzConfig *cfg, const YzFrame *f)
{
    /* 仅用于监听分类。即使未开启运动组，也可按现场设备表分开记数。 */
    if (!cfg || !f || f->dlc != 8 || f->id >= 0x7ffu || f->bus < 1 || f->bus > 2) return 0;
    for (unsigned i = 0; i < YZ_SIDES; ++i)
        if (matches(&cfg->track[i], f) || matches(&cfg->leg[i].dm, f)) return f->data[0] & 15u;
    return 0;
}

static unsigned be16(const uint8_t *b)
{
    return ((unsigned)b[0] << 8) | b[1];
}

static float signed_value(unsigned raw, unsigned maximum, float scale)
{
    return ((2.0f * raw - maximum) / maximum) * scale;
}

bool yz_receive(const YzChassis *c, YzFeedback *fb, const YzFrame *f, uint32_t now)
{
    if (!c || !fb || !f || f->dlc != 8 || f->id > 0x7ffu ||
        c->state == YZ_UNCONFIGURED || c->state == YZ_INVALID_CONFIG) return false;
    const YzConfig *cfg = &c->cfg;
    const uint8_t *p = f->data;
    if (cfg->groups & YZ_WHEELS) {
        for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
            const YzMotor w = cfg->wheel[i];
            if (f->bus != w.bus || f->id != 0x200u + w.id) continue;
            const unsigned angle = be16(p);
            const int raw = (int)be16(p + 2);
            const float rpm = (float)(raw < 32768 ? raw : raw - 65536);
            YzSample *prev = &fb->wheel[i];
            YzEncoder *enc = &fb->encoder[i];
            /* 先检查同帧的转速、电流和温度，即使角度无效也不能丢掉越限。 */
            const int word = (int)be16(p + 4);
            const int current = word < 32768 ? word : word - 65536;
            if (cfg->wheel_current_only || cfg->field.mode) {
                const int trip = cfg->field.mode ? cfg->field.rotor_trip_rpm :
                                 (cfg->sc_speed ? YZ_FAST_TRIP : YZ_RPM_TRIP);
                const int amp = cfg->field.mode ? cfg->field.current_trip : YZ_CURRENT_TRIP;
                const int temp = cfg->field.mode ? cfg->field.wheel_temp : YZ_TEMP_TRIP;
                if (!p[6] || p[6] >= temp || fabsf(rpm) > trip ||
                    current < -amp || current > amp) {
                    fb->wheel_trip |= 1u << i;
                    prev->fault = true;
                    return true;
                }
            }
            if (angle >= YZ_COUNTS) {
                if (cfg->wheel_current_only) ++fb->rejected_angles[i];
                else if (cfg->loops.enabled) yz_count_rotor(enc, angle, 0, 0);
                return false;
            }
            const uint32_t gap = now - prev->stamp_ms;
            const float ceiling = cfg->sc_speed ? c->drive_limit_rpm : cfg->max_rotor_rpm;
            const float bound = fmaxf(ceiling, fmaxf(fabsf(prev->speed), fabsf(rpm)));
            YzEncoder next = *enc;
            yz_count_rotor(&next, angle, gap, bound);
            /* 孤立坏点不改基准。下一帧跨过它与最后可信角度比较。
             * 持续异常不能续期。真正断档后建立新段，原控制仍会锁停。 */
            if (cfg->wheel_current_only && enc->valid && gap <= YZ_PHASE_MAX_AGE_MS &&
                next.epoch != enc->epoch) {
                ++fb->rejected_angles[i];
                return false;
            }
            *enc = next;
            fb->wheel_current[i] = (int16_t)current;
            *prev = (YzSample){.stamp_ms = now, .valid = true, .speed = rpm};
            return true;
        }
    }
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        for (unsigned leg = 0; leg < 2; ++leg) {
            /* 双腿专用版只查询履带的失能状态，不开放履带组输出。 */
            if (!(cfg->groups & (leg ? YZ_LEGS : YZ_TRACKS)) &&
                !(yz_pair(cfg->field.mode) && !leg)) continue;
            const YzDm *d = leg ? &cfg->leg[i].dm : &cfg->track[i];
            if (!matches(d, f)) continue;
            const unsigned vel = ((unsigned)p[3] << 4) | (p[4] >> 4);
            const unsigned tq = ((unsigned)(p[4] & 15u) << 8) | p[5];
            YzSample *s = leg ? &fb->leg[i] : &fb->track[i];
            const uint8_t status = p[0] >> 4;
            const bool unexpected_off = !status && (c->out.active & (leg ? YZ_LEGS : YZ_TRACKS));
            if (!fb->dm_trip && (status > 1 || unexpected_off)) fb->dm_trip = p[0];
            *s = (YzSample){.stamp_ms = now, .valid = true,
                .dm_status = status, .fault = status != 1u, /* 仅已使能且无故障时允许进入输出计算 */
                .mos_temp = p[6], .rotor_temp = p[7],
                .speed = signed_value(vel, 4095, d->range.VelocityMaxRadps),
                .position_rad = signed_value(be16(p + 1), 65535, d->range.PositionMaxRad),
                .torque_nm = signed_value(tq, 4095, d->range.TorqueMaxNm)};
            if (cfg->field.mode) {
                const unsigned k = (leg ? 2u : 0u) + i;
                const YzFieldLimits *lim = &cfg->field;
                if (!p[6] || !p[7] || p[6] >= lim->dm_temp[k] || p[7] >= lim->dm_temp[k] ||
                    fabsf(s->speed) >= lim->speed_trip_radps[k] ||
                    fabsf(s->torque_nm) >= lim->torque_trip_nm[k] ||
                    (yz_pair(lim->mode) && !leg && status != 0)) {
                    if (!fb->dm_trip) fb->dm_trip = p[0];
                    s->fault = true;
                }
            }
            return true;
        }
    }
    return false;
}
