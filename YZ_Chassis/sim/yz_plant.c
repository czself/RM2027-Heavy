/* 纯软件闭环。虚拟执行器只读线上字节，地形模型不读控制状态机。
 * 用于验证量纲、顺序和控制流程，不求解整机惯量、抓地力和支撑反力。 */
#include "yz_plant.h"
#include "board/yz_profile.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define DT (YZ_TICK_MS * 0.001f)
#define DEG 0.01745329252f
#define R YZ_WHEEL_RADIUS_M

/* 计算库不应直接调用硬件。任何绕开帧预览的发送都是测试失败。 */
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, CAN_TxHeaderTypeDef *h,
                                       const uint8_t *d, uint32_t *mailbox)
{
    (void)can; (void)h; (void)d; (void)mailbox;
    abort();
}

static float clamp(float a, float lo, float hi) { return fminf(hi, fmaxf(a, lo)); }

void yz_sbus(const YzPilot *p, uint8_t packet[ET08_FRAME_BYTES])
{
    static const unsigned centres[] = {1896, 1694, 1493, 554, 353, 151};
    memset(packet, 0, ET08_FRAME_BYTES);
    packet[0] = 0x0f;
    packet[23] = p->flags;
    for (unsigned i = 0; i < 16; ++i) {
        unsigned raw = i < 4 ? (unsigned)(p->ch[i] + 1024) : 1024;
        if (i == 4 && (unsigned)p->sb < 3) raw = centres[(p->sa ? 0 : 3) + p->sb];
        if (i == 5 && (unsigned)p->sc < 3) raw = centres[(p->sd ? 0 : 3) + p->sc];
        for (unsigned j = 0; j < 11; ++j) {
            unsigned bit = 11 * i + j;
            if (raw & (1u << j)) packet[1 + bit / 8] |= (uint8_t)(1u << (bit % 8));
        }
    }
}

/* 虚拟接线独立于实车表。真实的四个轮位 ID 由 yz_board_profile 提供。 */
bool yz_sim_init(YzSim *s, uint8_t groups, float height)
{
    if (!s || !(height >= 0 && height <= YZ_MAX_STEP_M)) return false;
    *s = (YzSim){.bus = {{1}, {2}}, .wheel_grip = 1, .resistance_nm = 2.5f,
                  .pilot = {.sb = YZ_DOWN, .sc = YZ_DOWN}};
    YzConfig cfg;
    if (!yz_board_profile(&cfg)) return false;
    cfg.groups = groups;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        cfg.wheel[i].bus = 1;
        cfg.wheel[i].sign = (i == 0 || i == 3) ? -1 : 1;
    }
    YzTuning t = yz_tuning_defaults();
    /* 合成拟合系数，不会编译进板端目标。 */
    t.wheel_power = (YzPowerModel){YZ_RMUL_WHEEL_W, 5.0f, 4.0f, 0.60f};
    t.home_rad = -43 * DEG;
    t.contact_nm = 1.6f;
    t.release_nm = 0.45f;
    t.leg_lag_rad = 0.013f;
    t.track_lag_radps = 1.5f;
    t.lag_ms = 180;
    cfg.max_track_radps = 9;
    cfg.leg_rate_radps = 0.60f;
    /* 使用实测模式、命令号、反馈号和量程。串行应答时序和增益仅用于仿真。 */
    /* 2.5 N·m 的模拟阻力在 Kd=2 时对应 1.25 rad/s 稳态速差。
     * 原 Kd=1.5 的超差工况保留在回归测试中。实车增益仍独立标定。 */
    cfg.dm = (YzDmControl){.track_mode = DM_MODE_MIT, .leg_mode = DM_MODE_MIT,
        .track_kd = 2.0f, .leg_kp = 120, .leg_kd = 1.2f, .serial_master_zero = true};
    for (unsigned i = 0; i < 2; ++i) {
        int sign = i ? -1 : 1;
        cfg.track[i] = (YzDm){{1, i + 5, sign}, 0, {12.5f, 30, 10}};
        cfg.leg[i] = (YzLeg){.dm = {{1, i + 7, sign}, 0, {12.5f, 10, 28}},
            .zero_rad = i ? -0.25f : 0.17f, .min_rad = -1.825f, .max_rad = -0.742f};
        s->plant.q[i] = t.home_rad;
    }
    s->plant.height = height;
    s->plant.x = height > 0 ? -0.30f : 0;
    return yz_motion_init(&s->motion, &cfg, &t) &&
           yz_bind(&s->devices, &cfg, &s->bus[0], &s->bus[1]);
}

bool yz_sim_cascade(YzSim *s, uint8_t groups, float height)
{
    if (!yz_sim_init(s, groups, height)) return false;
    YzConfig cfg = s->motion.core.cfg;
    /* 履带内环模型 Kd/J 约 83 /s。外环取 22 /s，减小 16 位角度量化
     * 对速度和力矩的扰动。仅为仿真比较值，实车表保持未标定。 */
    cfg.loops = (YzCascadeTune){.enabled = true,
        .wheel = {{8,.25f}, {8,.25f}, {8,.25f}, {8,.25f}},
        .track = {{22,1.4f}, {22,1.4f}}, .track_wrap_rad = {25,25},
        .leg_kp = {90,90}};
    return yz_motion_init(&s->motion, &cfg, &s->motion.tune);
}

static unsigned encode(float value, float range, unsigned peak)
{
    return (unsigned)lroundf((clamp(value/range, -1, 1) + 1) * 0.5f * peak);
}

static bool feedback(YzSim *s)
{
    const YzChassis *c = &s->motion.core;
    YzPlant *p = &s->plant;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        /* 用独立转子模型或外部动力学回写的速度，不能用控制器目标生成角度。
         * 反馈断开期间物理位置仍继续变化。 */
        p->rotor_counts[i] = fmodf(p->rotor_counts[i] + p->rpm[i] *
                                   (DT * YZ_COUNTS / 60.0f), YZ_COUNTS);
        const uint16_t angle = (uint16_t)lroundf(p->rotor_counts[i]) & (YZ_COUNTS - 1);
        if (s->mute_wheel == i + 1) continue;
        const uint16_t raw = (uint16_t)lroundf(p->rpm[i]);
        const uint16_t amps = (uint16_t)p->current[i];
        YzFrame f = {.bus = 1, .dlc = 8, .id = 0x201 + i,
            .data = {(uint8_t)(angle >> 8), (uint8_t)angle, (uint8_t)(raw >> 8), (uint8_t)raw,
                     (uint8_t)(amps >> 8), (uint8_t)amps, 30, 0}};
        if (!yz_receive(c, &s->fb, &f, s->now)) return false;
    }
    if (c->cfg.groups != YZ_ALL) return true;
    for (unsigned j = 0; j < 4; ++j) {
        const unsigned i = j % 2;
        const bool leg = j >= 2;
        const int sign = i ? -1 : 1;
        if (!leg) p->track_angle[i] = remainderf(p->track_angle[i] - 2 * sign * p->pulley[i] * DT, 25);
        if (s->mute_dm == j + 5) continue;
        const float motor = (i ? -0.25f : 0.17f) + sign * p->q[i];
        unsigned pos = encode(leg ? motor : p->track_angle[i], 12.5f, 65535);
        unsigned v = encode(leg ? sign * p->qdot[i] : -2 * sign * p->pulley[i], leg ? 10 : 30, 4095);
        unsigned tq = encode(leg ? 0 : -sign * p->torque[i], leg ? 28 : 10, 4095);
        unsigned status = p->enabled[j] ? 1 : 0;
        YzFrame f = {.bus = 1, .dlc = 8, .id = 0,
            .data = {(uint8_t)((status << 4) | (5 + j)), (uint8_t)(pos >> 8), (uint8_t)pos,
                     (uint8_t)(v >> 4), (uint8_t)((v << 4) | (tq >> 8)), (uint8_t)tq, 30, 30}};
        if (!yz_receive(c, &s->fb, &f, s->now)) return false;
    }
    return true;
}

/* 独立按位解码，不引用控制器的目标、增益或解码结果。
 * 电机反馈和加速度来自同一次力矩计算，地形只提供接触状态。 */
static bool mit_step(YzSim *s, unsigned j, const uint8_t *b)
{
    const unsigned i = j % 2;
    const bool leg = j >= 2;
    const float sign = i ? -1 : 1;
    const unsigned pos = 256u * b[0] + b[1], vel = 16u * b[2] + (b[3] >> 4);
    const unsigned kp = 256u * (b[3] & 15u) + b[4], kd = 16u * b[5] + (b[6] >> 4);
    const unsigned tq = 256u * (b[6] & 15u) + b[7];
    if (!kd || (leg ? !kp : (kp || pos != 32767))) return false;
    if (tq != 2047 && (leg || tq != 2048 || vel != 2047)) return false;
    /* 先减去中点，避免单精度下正负半格不对称。 */
    const float x = (2 * (int)pos - 65535) * (12.5f / 65535.0f);
    const float v = (2 * (int)vel - 4095) * ((leg ? 10 : 30) / 4095.0f);
    const float ff = (2 * (int)tq - 4095) * ((leg ? 28 : 10) / 4095.0f);
    const float k = kp * (500.0f / 4095.0f), d = kd * (5.0f / 4095.0f);
    YzPlant *p = &s->plant;
    if (leg) {
        if (fabsf(v) > .60f) return false;
        const float goal = sign * (x - (i ? -0.25f : 0.17f));
        if (goal < -1.825f || goal > -0.742f) return false;
        const float u = k * (goal - p->q[i]) + d * (sign * v - p->qdot[i]) + sign * ff;
        const float inertia = i ? 0.0065f : 0.006f;
        p->qdot[i] += DT * (clamp(u, -28, 28) + s->leg_load_nm[i]) / inertia;
        if (s->stuck_both || (s->stuck_leg && i)) p->qdot[i] = 0;
        p->q[i] += DT * p->qdot[i];
        return p->q[i] >= -1.825f && p->q[i] <= -0.742f;
    }
    if (fabsf(v) > 9) return false;
    const float speed = -2 * sign * p->pulley[i];
    const float motor = clamp(d * (v - speed) + ff, -10, 10);
    const bool loaded = ((p->touching && !s->no_contact) || s->high_load) &&
                        !(s->one_contact && i == YZ_RIGHT);
    if (!(s->resistance_nm >= 0 && isfinite(s->resistance_nm))) return false;
    const float drag = loaded ? s->resistance_nm : 0.12f * fminf(1, fabsf(speed));
    /* 先积分电机转矩，再施加反向摩擦。静止时阻力不能凭空驱动履带反转。 */
    const float inertia = 0.024f;
    const float free_speed = speed + DT * motor / inertia;
    const float next = copysignf(fmaxf(0, fabsf(free_speed) - DT * drag / inertia), free_speed);
    p->torque[i] = -sign * motor;
    p->pulley[i] = -0.5f * sign * next;
    if (s->stall_track && i == YZ_RIGHT) p->pulley[i] = 0;
    return true;
}

static bool actuate(YzSim *s)
{
    YzPlant *p = &s->plant;
    unsigned mask = 0;
    for (unsigned n = 0; n < s->frames.count; ++n) {
        const YzFrame *f = &s->frames.frame[n];
        const uint8_t *b = f->data;
        if (f->bus != 1 || f->dlc != 8) return false;
        if (f->id == 0x200) {
            if (mask & 16u) return false;
            for (unsigned i = 0; i < 4; ++i) {
                int raw = b[2*i] * 256 + b[2*i + 1];
                p->current[i] = raw < 32768 ? raw : raw - 65536;
                p->peak_current = fmaxf(p->peak_current, (float)abs(p->current[i]));
            }
            mask |= 16;
            continue;
        }
        if (f->id < 5 || f->id > 8) return false;
        unsigned j = f->id - 5, i = j % 2;
        if (mask & (1u << j)) return false;
        mask |= 1u << j;
        if (!memcmp(b, "\xff\xff\xff\xff\xff\xff\xff", 7)) {
            if (b[7] != 0xfc && b[7] != 0xfd) return false;
            p->enabled[j] = !s->no_ack && b[7] == 0xfc;
            if (j < 2) p->pulley[i] = p->torque[i] = 0;
            else p->qdot[i] = 0;
            continue;
        }
        if (!p->enabled[j] || !mit_step(s, j, b)) return false;
    }
    return mask == (s->motion.core.cfg.groups == YZ_ALL ? 31u : 16u);
}

/* 台阶顶点与圆轮相切时的轮心高度，减去 R。x=0 为台阶棱边。 */
static float ground(float x, float h)
{
    if (x <= -R) return 0;
    if (x >= 0) return h;
    return fmaxf(0, h - R + sqrtf(fmaxf(0, R*R - x*x)));
}

/* 履带直线段的外切包络。额外 4 mm 为仿真假设的带厚，非实测节圆。 */
static float ramp(float x, float h, float pitch)
{
    const float alpha = 62.146788f * DEG + pitch, radius = 0.062811f + 0.004f;
    if (x >= -radius * sinf(alpha)) return 0;
    return h - R + (radius + x * sinf(alpha)) / cosf(alpha);
}

static bool terrain(YzSim *s, float dx)
{
    YzPlant *p = &s->plant;
    const float h = p->height;
    const float pulley = fminf(p->pulley[0], p->pulley[1]);
    YzPoint axle;
    float guide_phi;
    if (!yz_axle_delta((p->q[0] + p->q[1]) * 0.5f, 0, &axle) ||
        !yz_guide_pitch(R, &guide_phi)) return false;
    const float len = hypotf(axle.x, axle.z);
    const float slope = atan2f(axle.z, axle.x);
    /* 直带段限制水平速度，前轮转入圆弧时再限制沿弧位移。
     * 棱边刚碰到竖直轮面时 dx/ds 接近零，直接按平地轮速积分会跳高。 */
    float travel = 0;
    if (p->touching && dx > 0) {
        travel = s->loose_track ? 0 : DT * fmaxf(0, pulley) * 0.0628f;
        dx = fminf(dx, travel * cosf(62.146788f * DEG + p->pitch));
        if (p->x + dx > -R && p->x < 0) {
            const float theta = acosf(clamp(-p->x / R, 0, 1));
            float stop = -R * cosf(theta + travel / R);
            if (p->x <= -R && p->front_z < h - R) stop = -R;
            dx = fminf(dx, fmaxf(0, stop - p->x));
        }
    }
    p->x += dx;
    const float x = p->x;
    const float floor = ground(x, h);
    float z = floor;
    if (x < 0) {
        /* 以实际曲柄角求车架俯仰和履带/前轮的非穿透接触高度。 */
        float lo = floor, hi = h;
        for (unsigned k = 0; k < 20; ++k) {
            float mid = (lo + hi) * 0.5f;
            float phi = asinf(mid / len) - slope;
            if (ramp(x, h, phi) > mid) lo = mid;
            else hi = mid;
        }
        z = hi;
        if (x == -R) z = fmaxf(z, fminf(h - R, p->front_z + travel));
    }
    p->front_z = z;
    float phi = asinf(z / len) - slope;
    p->touching = x < 0 && (z > 0.0001f || ramp(x, h, phi) > 0);
    /* 越沿后前轮在顶面。后轮或导轮中先落下的一方限制仰角。 */
    if (x >= YZ_GUIDE_BEHIND_M) {
        float lo = -slope, hi = fminf(phi, guide_phi);
        for (unsigned k = 0; k < 22; ++k) {
            float mid = (lo + hi) * 0.5f;
            float xr = x - len * cosf(mid + slope);
            if (z - len * sinf(mid + slope) < ground(xr, h)) hi = mid;
            else lo = mid;
        }
        phi = lo;
    }
    p->pitch = phi;
    p->rear_x = x - len * cosf(phi + slope);
    p->rear_z = z - len * sinf(phi + slope);
    p->guide_x = x - YZ_GUIDE_BEHIND_M * cosf(phi) + YZ_GUIDE_DROP_M * sinf(phi);
    p->guide_gap = z + R - YZ_GUIDE_BEHIND_M * sinf(phi) - YZ_GUIDE_DROP_M * cosf(phi)
                     - YZ_GUIDE_RADIUS_M - (p->guide_x > 0 ? h : 0);
    if (yz_sim_support(p)) p->guide_supported = true;
    if (p->rear_x > -R && p->rear_x < 0 && p->rear_z > h - R &&
        fabsf(p->rear_z - ground(p->rear_x, h)) < 0.0002f) p->rolled = true;
    if (p->rear_x > 0 && fabsf(p->rear_z - h) < 0.0002f) p->crossed = true;
    return isfinite(phi) && p->front_z + 1e-5f >= floor &&
        p->rear_z + 1e-5f >= ground(p->rear_x, h) && p->guide_gap >= -1e-5f;
}

bool yz_sim_support(const YzPlant *p)
{
    return p->guide_x > 0.005f && fabsf(p->guide_gap) < 0.001f &&
           p->rear_x < -R && fabsf(p->rear_z) < 0.002f;
}

static bool physics(YzSim *s)
{
    YzPlant *p = &s->plant;
    float w[4];
    for (unsigned i = 0; i < 4; ++i) {
        /* 有粘性阻尼的一阶转子模型。两个常数仅用于闭环回归。 */
        p->rpm[i] += DT * (20 * p->current[i] - 8 * p->rpm[i]);
        if (s->wheel_load[i] > 0)
            p->rpm[i] = copysignf(fmaxf(0, fabsf(p->rpm[i]) - DT * 20 * s->wheel_load[i]), p->rpm[i]);
        if (s->stalled || s->stuck_wheel == i + 1) p->rpm[i] = 0;
        const float sign = (i == 0 || i == 3) ? -1 : 1;
        w[i] = sign * p->rpm[i] * R / (4 * YZ_RADPS_TO_RPM * YZ_P19_REDUCTION);
    }
    /* 独立按实际接线解算，避免用控制器给定替代实测速度。 */
    float vx = w[0] + w[1] + w[2] + w[3], vy = w[0] - w[1] + w[2] - w[3];
    float yaw = (w[0] - w[1] - w[2] + w[3]) * 2 /
                (s->motion.core.cfg.geometry.WheelbaseM + YZ_TRACK_WIDTH_M);
    yaw += s->yaw_disturbance_radps;
    p->speed = (ChassisVelocity_TypeDef){vx, vy, yaw};
    p->top_speed = fmaxf(p->top_speed, hypotf(vx, vy));
    p->max_skew = fmaxf(p->max_skew, fabsf(p->q[0] - p->q[1]));
    if (p->height > 0) return terrain(s, vx * DT * s->wheel_grip);
    p->x += DT * (vx * cosf(p->yaw) - vy * sinf(p->yaw));
    p->y += DT * (vx * sinf(p->yaw) + vy * cosf(p->yaw));
    p->yaw += DT * yaw;
    return true;
}

bool yz_sim_tick(YzSim *s)
{
    s->now += YZ_TICK_MS;
    if ((s->ticks++ % 3) == 0 && !s->mute_radio) {
        uint8_t packet[ET08_FRAME_BYTES];
        yz_sbus(&s->pilot, packet);
        s->radio.flat_only = s->motion.core.cfg.sc_speed;
        yz_radio_feed(&s->radio, packet, sizeof packet, s->now);
    }
    if (!feedback(s)) return false;
    if (s->imu_present) {
        const YzImuSample sample = {.stamp_ms = s->now, .accel_g = {0, 0, 1},
            .gyro_radps = {0, 0, s->plant.speed.YawRadps + s->gyro_bias_radps}};
        yz_motion_imu(&s->motion, s->now, s->imu_dropout ? NULL : &sample, &s->radio, &s->fb);
    }
    yz_motion_tick(&s->motion, s->now, &s->radio, &s->fb);
    return yz_motion_frames(&s->frames, &s->devices, &s->motion) && actuate(s) && physics(s);
}
