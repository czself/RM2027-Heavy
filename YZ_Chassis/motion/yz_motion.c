#include "yz_motion.h"
#include "yz_field.h"
#include <math.h>
#include <stddef.h>

const char *yz_stage_name(YzStage stage)
{
    static const char *const names[] = {
        "locked", "ready", "starting", "drive", "manual", "wait",
        "seek", "lift", "cross", "settle", "confirm", "retract",
        "exit", "level", "verify", "done", "fault",
        "preflight", "refresh", "pair_wait", "pair_extend", "pair_hold",
        "pair_confirm", "pair_return", "pair_settle", "disabling"
    };
    return (unsigned)stage < sizeof names / sizeof *names ? names[stage] : "invalid";
}

float yz_step_height(YzSwitch selection)
{
    static const float h[] = {YZ_MAX_STEP_M, 0.150f, 0.100f};
    return (unsigned)selection <= YZ_DOWN ? h[selection] : NAN;
}

YzTuning yz_tuning_defaults(void)
{
    return (YzTuning){.wheel_power = {.budget_w = YZ_RMUL_WHEEL_W},
        .speed_mps = 1, .yaw_radps = 1.5f,
        .accel_mps2 = 1.5f, .yaw_accel_radps2 = 3,
        .crawl_mps = 0.12f, .crawl_accel_mps2 = 0.4f,
        .pulley_radps = 3, .transfer_m = 0.25f, .skew_rad = 0.04f};
}

static bool positive(float x) { return isfinite(x) && x > 0; }

/* 只有显式选择四轮低速串级的固件可单独使用电流限幅。
 * yz_step 逐轴检查 PI 输出，未完成标定的其他配置仍须拒绝。 */
static bool wheel_limits_valid(const YzConfig *cfg, const YzTuning *t)
{
    const YzPowerModel *p = &t->wheel_power;
    if (!cfg->wheel_current_only) return !cfg->sc_speed && yz_power_valid(p);
    return cfg->groups == YZ_WHEELS && cfg->loops.enabled &&
           cfg->wheel_pi.CurrentLimit <= YZ_CURRENT_MAX &&
           (cfg->sc_speed ? cfg->max_rotor_rpm == YZ_FAST_RPM : cfg->max_rotor_rpm <= YZ_RPM_MAX) &&
           t->speed_mps <= .18f && t->yaw_radps <= .40f &&
           t->accel_mps2 <= .90f && t->yaw_accel_radps2 <= 2.0f &&
           !p->budget_w && !p->idle_w && !p->motion_w && !p->copper_w;
}

static float leg_lead(const YzConfig *cfg, const YzTuning *t)
{
    return fminf(cfg->leg_rate_radps * cfg->feedback_ms * 0.001f, 0.5f * t->skew_rad);
}

bool yz_motion_init(YzMotion *m, const YzConfig *cfg, const YzTuning *t)
{
    if (!m) return false;
    const YzConfig copy = cfg ? *cfg : (YzConfig){0};
    const YzTuning limits = t ? *t : (YzTuning){0};
    *m = (YzMotion){.tune = limits, .stage = YZ_LOCKED, .reason = YZ_CONFIG};
    if (!cfg || !t) return false;
    t = &m->tune;
    if (yz_init(&m->core, &copy) != YZ_NEED_STOP ||
        (!yz_pair(copy.field.mode) && copy.groups != YZ_WHEELS && copy.groups != YZ_ALL) ||
        copy.max_step_ms < YZ_TICK_MS ||
        (!yz_pair(copy.field.mode) && !wheel_limits_valid(&copy, t)) ||
        !positive(t->speed_mps) || !positive(t->yaw_radps) ||
        !positive(t->accel_mps2) || !positive(t->yaw_accel_radps2)) return false;
    if (copy.groups == YZ_ALL) {
        float pitch;
        YzPoint home, under_guide;
        if (!positive(t->crawl_mps) || t->crawl_mps > t->speed_mps ||
            !positive(t->crawl_accel_mps2) || t->crawl_accel_mps2 > t->accel_mps2 ||
            !positive(t->pulley_radps) || fabsf(yz_track_motor_radps(t->pulley_radps)) > copy.max_track_radps ||
            !(t->transfer_m > 0 && t->transfer_m < 0.29f) ||
            !positive(t->skew_rad) || !positive(t->contact_nm) ||
            !positive(t->release_nm) || t->release_nm >= t->contact_nm ||
            !positive(t->leg_lag_rad) || t->leg_lag_rad >= leg_lead(&copy, t) ||
            !positive(t->track_lag_radps) ||
            t->track_lag_radps >= fabsf(yz_track_motor_radps(t->pulley_radps)) ||
            t->lag_ms <= copy.feedback_ms || t->lag_ms >= 5500 ||
            !yz_guide_pitch(copy.geometry.WheelRadiusM, &pitch) ||
            !yz_axle_delta(t->home_rad, 0, &home) ||
            !yz_axle_delta(t->home_rad, pitch, &under_guide) ||
            /* 导轮支撑时后轴须高于台沿，不能用沿竖壁上移替代滚边。 */
            under_guide.z >= copy.geometry.WheelRadiusM ||
            /* 俯角导致车架坐标下后轴低约 11.6 mm 时，底板间隙已接近零。 */
            t->home_rad < -1.1f || home.z <= 0.01162f || home.z >= 0.075f) return false;
        /* 后轴低于前轴。两轮在水平地面时，车架有俯角。 */
        m->core.cfg.geometry.WheelbaseM = hypotf(home.x, home.z);
        for (unsigned i = 0; i < YZ_SIDES; ++i) {
            const YzLeg *leg = &copy.leg[i];
            if (leg->min_rad > t->home_rad || leg->max_rad < t->home_rad ||
                t->leg_lag_rad <= 4.0f * leg->dm.range.PositionMaxRad / 65535.0f ||
                t->track_lag_radps <= 4.0f * copy.track[i].range.VelocityMaxRadps / 4095.0f ||
                t->contact_nm >= copy.track[i].range.TorqueMaxNm) return false;
        }
        for (unsigned i = 0; i < 3; ++i) {
            float h = yz_step_height((YzSwitch)i);
            if (!yz_crank_for_height(h, 0, &m->raised[i]) ||
                !yz_crank_for_height(h, pitch, &m->support[i])) return false;
        }
    }
    if (copy.field.mode && !yz_field_valid(m)) return false;
    m->reason = YZ_OK;
    return true;
}

void yz_motion_enter(YzMotion *m, YzStage stage)
{
#if YZ_CHASSIS_IMU
    yz_imu_release(&m->imu);
#endif
    m->stage = stage;
    m->field.phase_begin_ms = m->last_ms;
    m->field.steady_ms = m->field.suspect_ms = 0;
    m->field.confirm_armed = false;
    m->distance_m = m->peak_distance_m = m->loaded_m = 0;
    m->stop_start_m = m->stop_left_m = m->stop_yaw_rad = 0;
    m->stage_ms = m->dwell_ms = m->load_ms = 0;
    m->dwelling = m->recheck_stop = false;
    m->lift_wait_tracks = false;
    m->confirmed_down = m->paused = m->settled = false;
    if (stage == YZ_PAIR_EXTEND || stage == YZ_PAIR_RETURN) {
        const bool returning=stage==YZ_PAIR_RETURN;
        const float dir=yz_pair_direction(m->core.cfg.field.mode,returning);
        for (unsigned i=0;i<YZ_SIDES;i++)
            m->field.stroke_peak[i]=dir*(returning ? m->field.turnaround[i] : m->field.origin[i]);
    }
    if (stage == YZ_SEEK) m->free_running = false;
    if (stage == YZ_CONFIRM || stage == YZ_VERIFY) {
        m->guard_ms = m->last_ms;
        m->sd_was_up = true; /* 只有 SD 上位运行时才可能进入确认。 */
    }
    if (stage == YZ_READY || stage == YZ_LOCKED) {
        m->track_split_ms = 0;
        m->lagged_dm = m->missing_wheels = 0;
        for (unsigned i = 0; i < YZ_SIDES; ++i) m->track_ms[i] = m->leg_ms[i] = 0;
    }
}

void yz_motion_abort(YzMotion *m, uint32_t now, YzReason reason)
{
    if (!m || m->reason == YZ_CONFIG) return;
    if (m->field.engaged) {
        m->field.closing = true;
        m->field.complete = false;
    }
    if (m->stage != YZ_FAULT || (reason == YZ_TRANSPORT && !m->core.cfg.field.mode)) {
        /* 底层已锁定的故障码留在 core.state 中便于定位。 */
        if (reason != YZ_CONTROL || m->core.out.active)
            yz_step(&m->core, now, &(YzCommand){.stamp_ms = now, .estop = true}, NULL);
        yz_motion_enter(m, YZ_FAULT);
        m->reason = reason;
        m->guard_ms = now;
        m->body = (ChassisVelocity_TypeDef){0};
        m->pulley_radps = 0;
        m->power = (YzPowerReport){0};
    }
}

static bool newer(uint32_t a, uint32_t b)
{
    return a != b && a - b < UINT32_C(0x80000000);
}

/* 起步时两条履带按较慢一侧决定是否继续提速，方向在电机坐标中比较。
 * 只影响加速。满速跟随、减速、暂停和故障各用原有保护路径。 */
static bool track_ramp_lag(const YzMotion *m, const YzFeedback *fb, unsigned i)
{
    if (m->core.cfg.field.mode!=YZ_STEP_200 ||
        (m->stage!=YZ_SEEK && m->stage!=YZ_LIFT) ||
        !(m->pulley_radps>0 && m->pulley_radps<m->tune.pulley_radps)) return false;
    const float v=m->core.track_axis[i].nominal;
    const float lag=fabsf(v)-copysignf(1.f,v)*fb->track[i].speed;
    return lag>.5f*m->tune.track_lag_radps;
}

/* 同速指令下，单侧误差一正一负时，两边可能分别合格但相对速度已超差。
 * 用安装方向统一电机坐标。只在上阶寻边和抬升阶段检查。 */
static bool track_split(const YzMotion *m, const YzFeedback *fb)
{
    const YzConfig *c = &m->core.cfg;
    if (c->field.mode != YZ_STEP_200 || (m->stage != YZ_SEEK && m->stage != YZ_LIFT))
        return false;
    const float left = c->track[0].motor.sign * fb->track[0].speed;
    const float right = c->track[1].motor.sign * fb->track[1].speed;
    return fabsf(left - right) > m->tune.track_lag_radps;
}

/* 和限速后的上一帧比较，不用远处的最终目标。掉线交给底层反馈保护。 */
static YzReason following(YzMotion *m, const YzFeedback *fb, uint32_t delta)
{
    const YzConfig *cfg = &m->core.cfg;
    const YzOutput *out = &m->core.out;
    const bool pair = yz_pair(cfg->field.mode);
    if (out->active != (pair ? YZ_LEGS : YZ_ALL)) return YZ_OK;
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        const YzSample *a = &fb->leg[i], *b = &fb->track[i];
        if (!a->valid || a->fault || m->last_ms-a->stamp_ms > cfg->feedback_ms ||
            (!pair && (!b->valid || b->fault || m->last_ms-b->stamp_ms > cfg->feedback_ms)))
            continue;
        const bool lag = fabsf(a->position_rad - out->leg_rad[i]) > m->tune.leg_lag_rad;
        /* 校正量不能掩盖名义轨迹跟不上，也不能绕开原来的电机余量保护。 */
        const float baseline = cfg->loops.enabled ? m->core.track_axis[i].nominal
                                                  : out->track_radps[i];
        const bool slow = fmaxf(fabsf(b->speed - out->track_radps[i]),
                                 fabsf(b->speed - baseline)) > m->tune.track_lag_radps;
        m->leg_ms[i] = lag ? m->leg_ms[i] + delta : 0;
        m->track_ms[i] = !pair && (slow || track_ramp_lag(m,fb,i)) ? m->track_ms[i] + delta : 0;
        if (m->leg_ms[i] >= m->tune.lag_ms) {
            m->lagged_dm = cfg->leg[i].dm.motor.id;
            return YZ_LEG_LAG;
        }
        if (m->track_ms[i] >= m->tune.lag_ms) {
            m->lagged_dm = cfg->track[i].motor.id;
            return YZ_TRACK_LAG;
        }
    }
    m->track_split_ms = track_split(m, fb) ? m->track_split_ms + delta : 0;
    if (m->track_split_ms && m->track_split_ms >= m->tune.lag_ms) {
        m->lagged_dm = 0;
        return YZ_TRACK_LAG;
    }
    return YZ_OK;
}

static bool ready(const YzSample *s, uint32_t now, const YzMotion *m)
{
    return s->valid && !s->fault && now - s->stamp_ms <= m->core.cfg.feedback_ms &&
           newer(s->stamp_ms, m->guard_ms);
}

static uint8_t missing_wheels(const YzMotion *m, const YzFeedback *fb, uint32_t now)
{
    uint8_t missing = 0;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const YzSample *w = &fb->wheel[i];
        if (!w->valid || w->fault || !isfinite(w->speed) ||
            now - w->stamp_ms > m->core.cfg.feedback_ms) missing |= 1u << i;
    }
    return missing;
}

static bool all_ready(const YzMotion *m, const YzFeedback *fb, uint32_t now)
{
    const YzConfig *cfg = &m->core.cfg;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
        if (!ready(&fb->wheel[i], now, m)) return false;
    if (cfg->groups == YZ_ALL) {
        for (unsigned i = 0; i < YZ_SIDES; ++i)
            if (!ready(&fb->leg[i], now, m) || !ready(&fb->track[i], now, m)) return false;
    }
    return true;
}

static bool reachable(const YzMotion *m)
{
    if (m->mode == YZ_DOWN) return true;
    if (m->core.cfg.groups != YZ_ALL) return false;
    if (m->mode == YZ_UP) {
        for (unsigned i = 0; i < YZ_SIDES; ++i) {
            const YzLeg *l = &m->core.cfg.leg[i];
            if (l->min_rad > m->raised[m->height] || m->support[m->height] > m->tune.home_rad) return false;
        }
    }
    return true;
}

static float limit(float value, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, value));
}

/* 向量限速、限加速度，斜向不放大最大速度。 */
#if YZ_CHASSIS_IMU
void yz_motion_imu(YzMotion *m, uint32_t now, const YzImuSample *sample,
                   const YzRadio *rc, const YzFeedback *fb)
{
    if (!m || !m->core.cfg.sc_speed) return;
    bool still = !m->core.out.active && (!rc || !rc->valid || !rc->enabled);
    bool fresh = fb && !fb->wheel_trip;
    for (unsigned i = 0; fb && i < WHEEL_COUNT; ++i) {
        const YzSample *s = &fb->wheel[i];
        if (!s->valid || s->fault || now - s->stamp_ms > YZ_PHASE_MAX_AGE_MS) fresh = false;
        else if (fabsf(s->speed) > 12) still = false;
    }
    ChassisVelocity_TypeDef measured;
    const bool wheels = fresh && yz_measure_wheels(&m->core.cfg, fb, &measured);
    yz_imu_feed(&m->imu, sample, now, still, wheels ? measured.YawRadps : NAN);
}

static bool wheels_saturated(const YzChassis *c)
{
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
        if (fabsf(c->out.rotor_rpm[i]) >= .98f * c->drive_limit_rpm ||
            fabsf((float)c->out.current[i]) >= .98f * c->cfg.wheel_pi.CurrentLimit) return true;
    return false;
}
#endif

static void drive(YzMotion *m, const YzRadio *r, float dt)
{
    const YzTuning *t = &m->tune;
    float x = r->forward, y = r->left;
    const float mag = hypotf(x, y);
    /* 大幅纯平移接近对角线时，两只弱轮的残量来自两杆轴之差。
     * 在 8% 内让这对轮自然停转，至 16% 平滑退出。保留微动与混合转向。 */
    if (m->core.cfg.wheel_current_only && !r->yaw && mag > .5f) {
        const float ax = fabsf(x), ay = fabsf(y);
        const float ratio = fabsf(ax - ay) / (ax + ay);
        if (ratio < .16f) {
            const float blend = fminf(1, (.16f - ratio) / .08f) * fminf(1, (mag - .5f) * 4);
            const float equal = mag * .70710678f;
            x = copysignf(ax + blend * (equal - ax), x);
            y = copysignf(ay + blend * (equal - ay), y);
        }
    }
    float speed = t->speed_mps, yaw = t->yaw_radps;
    if (m->core.cfg.sc_speed) {
        /* 平地读实时 SC，切换不重启也不改变解锁状态。 */
        float cap = YZ_RPM_MAX;
        if (r->height == YZ_MIDDLE) {
            speed = YZ_MID_MPS;
            yaw = YZ_MID_RADPS;
            cap = YZ_MID_RPM;
        } else if (r->height == YZ_UP) {
            speed = YZ_FAST_MPS;
            yaw = YZ_FAST_RADPS;
            cap = YZ_FAST_RPM;
        }
        const float slew = t->accel_mps2 * dt * m->core.cfg.wheel_reduction *
                           YZ_RADPS_TO_RPM / m->core.cfg.geometry.WheelRadiusM;
        m->core.drive_limit_rpm += limit(cap - m->core.drive_limit_rpm, -slew, slew);
        m->height = r->height;
    }
    const float scale = speed / fmaxf(1, hypotf(x, y));
    float dx = x * scale - m->body.ForwardMps;
    float dy = y * scale - m->body.LeftMps;
    float rate = t->accel_mps2 * dt;
    float k = rate / fmaxf(rate, hypotf(dx, dy));
    m->body.ForwardMps += dx * k;
    m->body.LeftMps += dy * k;
    rate = t->yaw_accel_radps2 * dt;
    m->body.YawRadps += limit(yaw * r->yaw - m->body.YawRadps, -rate, rate);
#if YZ_CHASSIS_IMU
    if (m->core.cfg.sc_speed) {
        /* 遥控斜坡单独保存。IMU 修正只作用于本拍送往逆解的命令。 */
        yz_imu_yaw(&m->imu, m->last_ms, dt, m->body.YawRadps, yaw,
                   hypotf(m->body.ForwardMps, m->body.LeftMps),
                   mag > 0, r->yaw != 0, wheels_saturated(&m->core));
    }
#endif
}

static void together(YzMotion *m, float q)
{
    m->target[0] = m->target[1] = q;
}

static void sync_legs(const YzMotion *m, const float q[2], YzCommand *cmd)
{
    cmd->crank_rad[0] = m->target[0];
    cmd->crank_rad[1] = m->target[1];
    if (m->paused || m->lift_wait_tracks || m->target[0] != m->target[1]) return;
    const float lead = leg_lead(&m->core.cfg, &m->tune);
    const float lo = fminf(q[0], q[1]), hi = fmaxf(q[0], q[1]);
    float common = m->target[0];
    /* 两侧同向时，以慢侧为基准，快侧只等待，不为追平而反向。 */
    if (common < lo) common = fminf(lo, fmaxf(common, hi - lead));
    if (common > hi) common = fmaxf(hi, fminf(common, lo + lead));
    cmd->crank_rad[0] = cmd->crank_rad[1] = common;
}

static bool reached(const float q[2], float goal)
{
    return fabsf(q[0] - goal) < 0.005f && fabsf(q[1] - goal) < 0.005f;
}

/* 不把同一份反馈在多个控制周期内重复计时。返回最旧的新样本的年龄，
 * 任一设备本周期未更新则打断连续判定。掉线锁停仍由反馈超时检查负责。 */
static uint32_t sample_age(YzMotion *m, const YzFeedback *fb)
{
    const YzSample *group[] = {fb->wheel, fb->track, fb->leg};
    unsigned slot = 0;
    uint32_t oldest = 0;
    for (unsigned g = 0; g < 3; ++g) {
        for (unsigned i = 0; i < (g ? YZ_SIDES : WHEEL_COUNT); ++i, ++slot) {
            const YzSample *s = &group[g][i];
            const uint32_t age = m->last_ms - s->stamp_ms;
            if (!s->valid || s->fault || age > m->core.cfg.feedback_ms ||
                m->sample_ms[slot] == s->stamp_ms) oldest = UINT32_MAX;
            else if (age > oldest) oldest = age;
            m->sample_ms[slot] = s->stamp_ms;
        }
    }
    return oldest;
}

static bool dwell(YzMotion *m, bool condition, uint32_t age, uint32_t required)
{
    if (!condition || age == UINT32_MAX) {
        m->dwelling = false;
        m->dwell_ms = 0;
        return false;
    }
    if (!m->dwelling) {
        m->dwelling = true;
        m->dwell_start_ms = m->last_ms;
    }
    const uint32_t elapsed = m->last_ms - m->dwell_start_ms;
    m->dwell_ms = elapsed > age ? elapsed - age : 0;
    return m->dwell_ms >= required;
}

static bool wheels_still(const YzConfig *cfg, const YzFeedback *fb, ChassisVelocity_TypeDef v)
{
    if (fabsf(v.ForwardMps) >= 0.015f || fabsf(v.LeftMps) >= 0.015f ||
        fabsf(v.YawRadps) >= 0.03f) return false;
    /* 麦轮有四个转速和三个车体自由度。轮速反向抵消也不能当作停车。 */
    const float rpm = 0.015f * cfg->wheel_reduction * YZ_RADPS_TO_RPM / cfg->geometry.WheelRadiusM;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
        if (fabsf(fb->wheel[i].speed) >= rpm) return false;
    return true;
}

/* 按剩余轮程提前减速，末段允许 0.2 mm 数值余量。到位另看实测速率。 */
static float approach(const YzTuning *t, float remaining)
{
    if (remaining <= 0.0002f) return 0;
    return fminf(t->crawl_mps, sqrtf(2.0f * t->crawl_accel_mps2 * remaining));
}

static bool confirm_stop(YzMotion *m, const YzRadio *r, const YzFeedback *fb,
                         const float q[2], float goal, bool stopped)
{
    bool steady = stopped && reached(q, goal) &&
                  !r->forward && !r->left && !r->yaw && !r->extend;
    for (unsigned i = 0; i < YZ_SIDES; ++i)
        if (fabsf(fb->leg[i].speed) > 0.03f)
            steady = false;
    /* 每次只消费进入确认状态之后的新遥控帧。提前上拨不能排队等生效。 */
    if (!steady) m->confirmed_down = false;
    if (r->sd_transition || !newer(r->stamp_ms, m->guard_ms)) return false;
    m->guard_ms = r->stamp_ms;
    const bool accept = steady && r->proceed && m->confirmed_down;
    if (r->proceed) m->confirmed_down = false;
    else if (m->sd_was_up) m->confirmed_down = steady;
    m->sd_was_up = r->proceed;
    return accept;
}

static bool tracks_forward(const YzMotion *m, const YzFeedback *fb)
{
    if (track_split(m, fb)) return false;
    const float nominal = yz_track_motor_radps(m->tune.pulley_radps);
    for (unsigned i = 0; i < YZ_SIDES; ++i) {
        const float target = nominal * m->core.cfg.track[i].motor.sign;
        if (fabsf(target - fb->track[i].speed) > m->tune.track_lag_radps) return false;
    }
    return true;
}

static float exit_travel(const YzMotion *m)
{
    return m->core.cfg.geometry.WheelbaseM - YZ_GUIDE_BEHIND_M + 0.08f;
}

/* 每个运动阶段都在处理暂停之前检查。后退以已到达的最远点为基准。 */
static bool within_travel(YzMotion *m, ChassisVelocity_TypeDef v, float dt, bool pause)
{
    const float speed = v.ForwardMps;
    if (!isfinite(speed) || speed < -0.08f || speed > 2 * m->tune.crawl_mps + 0.04f ||
        fabsf(v.LeftMps) > 0.06f || fabsf(v.YawRadps) > 0.18f) return false;
    m->distance_m += speed * dt;
    const YzFieldLimits *f = &m->core.cfg.field;
    if (f->mode == YZ_STEP_200) {
        m->field.lateral_m += v.LeftMps*dt;
        m->field.yaw_rad += v.YawRadps*dt;
        if (fabsf(m->field.lateral_m) > f->max_lateral_m ||
            fabsf(m->field.yaw_rad) > f->max_yaw_rad) return false;
    }
    m->peak_distance_m = fmaxf(m->peak_distance_m, m->distance_m);
    if (m->peak_distance_m - m->distance_m > 0.010f) return false;
    /* 暂停可有短暂滑行，长时间持续滑动不能在恢复后算作有效行程。 */
    const bool holding = m->stage == YZ_CONFIRM || m->stage == YZ_RETRACT ||
                         m->stage == YZ_VERIFY;
    if (pause || holding || m->stage == YZ_SETTLE || m->stage == YZ_LEVEL) {
        /* 累计有符号位移，避免零速附近正负抖动在长时间等待中单向累加。 */
        m->stop_left_m += v.LeftMps * dt;
        m->stop_yaw_rad += v.YawRadps * dt;
        const float span = hypotf(m->core.cfg.geometry.WheelbaseM,
                                  m->core.cfg.geometry.TrackWidthM) * 0.5f;
        const float drift = hypotf(m->distance_m - m->stop_start_m, m->stop_left_m) +
                            span * fabsf(m->stop_yaw_rad);
        if (drift > (holding ? 0.010f : 0.025f)) return false;
    } else {
        m->stop_start_m = m->distance_m;
        m->stop_left_m = m->stop_yaw_rad = 0;
    }
    switch (m->stage) {
    case YZ_SEEK:  return m->distance_m <= 0.45f;
    case YZ_LIFT:  return m->distance_m <= 0.28f;
    case YZ_CROSS: return m->distance_m <= m->tune.transfer_m + 0.025f;
    case YZ_EXIT:  return m->distance_m <= exit_travel(m) + 0.025f;
    default:       return true; /* 其余阶段已按停车滑行距离检查。 */
    }
}

/* 控制器只接触真实可测信号。导轮承重由操作者独立确认，不能由里程推断。 */
static YzReason climb(YzMotion *m, const YzRadio *r, const YzFeedback *fb,
                      const float q[2], uint32_t delta, YzCommand *cmd)
{
    const YzTuning *t = &m->tune;
    const float dt = (float)delta * 0.001f;
    const float raised = m->raised[m->height], support = m->support[m->height];
    const YzFieldLimits *f = &m->core.cfg.field;
    const bool field = f->mode == YZ_STEP_200;
    const bool legs_still = !field || yz_field_settled(fb);
    float pulley = 0, forward = 0;
    /* 暂停后仍按反馈累计滑行，避免恢复时多走一个制动距离。 */
    ChassisVelocity_TypeDef measured;
    if (!yz_measure_wheels(&m->core.cfg, fb, &measured)) return YZ_TRAVEL;
    const uint32_t age = sample_age(m, fb);
    const bool stopped = age != UINT32_MAX && wheels_still(&m->core.cfg, fb, measured) &&
                         fabsf(fb->track[0].speed) <= 0.10f && fabsf(fb->track[1].speed) <= 0.10f;
    /* 漏看下拨时保持暂停，直到控制周期确实采到 SD 下位。 */
    if (!r->proceed && !r->sd_transition) m->pauses = r->pauses;
    const bool pause = !r->proceed || m->pauses != r->pauses;
    const bool interrupted = m->stick_events != r->stick_events || m->lost != r->lost;
    m->stick_events = r->stick_events;
    m->lost = r->lost;
    if (m->stage >= YZ_SEEK && m->stage <= YZ_VERIFY &&
        !within_travel(m, measured, dt, pause)) return YZ_TRAVEL;
    if (field) {
        if (m->stage==YZ_LIFT) {
            const YzReason stroke=yz_field_check_stroke(m,q);
            if (stroke!=YZ_OK) return stroke;
        }
        /* 重心转交后只允许沿已确认的支承继续收腿。滑动、暂停或载荷回升
         * 作废旧确认，重新确认时固定当前角度，不倒回导轮相切角。 */
        if (m->stage == YZ_RETRACT && (pause || !stopped || !yz_field_unloaded(m,fb))) {
            for (unsigned i=0;i<2;++i) m->target[i] = m->field.frozen[i] = q[i];
            cmd->capture_legs = true;
            m->field.guide_observed = false;
            m->field.reconfirm = true;
            yz_motion_enter(m,YZ_CONFIRM);
            return YZ_OK;
        }
        if (m->stage == YZ_CROSS || (m->stage == YZ_SETTLE && !m->settled)) {
            if (!reached(q,raised)) return YZ_POSE;
            if (!m->field.load_observed || !yz_field_load(m,fb)) return YZ_LOAD;
        }
        if ((m->stage == YZ_EXIT || m->stage == YZ_LEVEL || m->stage == YZ_VERIFY) &&
            !reached(q,t->home_rad)) return YZ_POSE;
        if (m->stage == YZ_CROSS || m->stage == YZ_SETTLE) {
            bool suspect = false;
            for (unsigned i=0;i<2;++i) {
                const YzSample *a = &fb->track[i];
                /* 减速制动不算重新撞沿。零速后两种受力方向都需检查。 */
                const float effort = -m->core.cfg.track[i].motor.sign * a->torque_nm;
                if (effort >= t->contact_nm ||
                    (fabsf(a->speed)<.10f && fabsf(effort)>=t->contact_nm)) suspect = true;
            }
            m->field.suspect_ms = suspect ? m->field.suspect_ms+delta : 0;
            if (m->field.suspect_ms >= t->lag_ms) return YZ_CONTACT;
        }
    }
    if (m->stage == YZ_CONFIRM || m->stage == YZ_VERIFY) {
        /* 里程不能证明导轮承重或后轮登顶。两处各须一次新的 SD 下→上确认。 */
        bool guide = m->stage == YZ_CONFIRM;
        const bool clean = !interrupted && m->pauses == r->pauses;
        if (field) {
            bool pose = reached(q,guide ? support : t->home_rad);
            if (guide && m->field.reconfirm) {
                pose = fabsf(q[0]-m->field.frozen[0])<f->hold_drift_rad &&
                       fabsf(q[1]-m->field.frozen[1])<f->hold_drift_rad;
                if (!pose) return YZ_SUPPORT;
            }
            const bool steady = stopped && clean && legs_still && pose &&
                                (guide || m->field.guide_observed) && m->field.load_observed &&
                                yz_field_unloaded(m,fb);
            if (yz_field_confirm(m,r,dwell(m,steady,age,f->hold_ms))) {
                if (guide) m->field.guide_observed = true;
                else m->field.rear_observed = true;
                m->field.reconfirm = false;
                yz_motion_enter(m,guide ? YZ_RETRACT : YZ_DONE);
            }
            return YZ_OK;
        }
        if (confirm_stop(m, r, fb, q, guide ? support : t->home_rad, stopped && clean))
            yz_motion_enter(m, guide ? YZ_RETRACT : YZ_DONE);
        return YZ_OK;
    }
    if (m->stage == YZ_DONE) return YZ_OK;
    if (pause) {
        if (field && !m->paused) {
            yz_field_freeze(m,q,cmd);
        } else if (!m->paused) {
            cmd->capture_legs = true;
            m->target[0] = q[0];
            m->target[1] = q[1];
        }
        if (field && (fabsf(m->field.frozen[0]-q[0])>=f->hold_drift_rad ||
                      fabsf(m->field.frozen[1]-q[1])>=f->hold_drift_rad)) return YZ_LOAD;
        m->paused = true;
        m->dwell_ms = m->load_ms = 0;
        m->dwelling = false;
        if (m->stage == YZ_SEEK) m->free_running = false;
        if (field && m->stage == YZ_LIFT && !m->field.past_edge) m->loaded_m = 0;
        m->body.ForwardMps = m->pulley_radps = 0;
        return YZ_OK;
    }
    m->paused = false;
    if (m->stage == YZ_MANUAL) {
        const YzConfig *cfg = &m->core.cfg;
        const float lo = fmaxf(m->raised[YZ_UP],
                               fmaxf(cfg->leg[0].min_rad, cfg->leg[1].min_rad));
        const float average = (q[0] + q[1]) * 0.5f;
        const float lead = cfg->leg_rate_radps * cfg->feedback_ms * 0.001f;
        float goal = (m->target[0] + m->target[1]) * 0.5f -
                     r->extend * cfg->leg_rate_radps * dt;
        together(m, limit(limit(goal, average - lead, average + lead), lo, t->home_rad));
        forward = t->crawl_mps * r->forward;
        pulley = t->pulley_radps * r->forward;
    } else {
        if (m->stage == YZ_WAIT) yz_motion_enter(m, YZ_SEEK);
        m->stage_ms += delta;
        const float a = field ? -m->core.cfg.track[0].motor.sign * fb->track[0].torque_nm :
                                fabsf(fb->track[0].torque_nm);
        const float b = field ? -m->core.cfg.track[1].motor.sign * fb->track[1].torque_nm :
                                fabsf(fb->track[1].torque_nm);
        const bool unloaded = fabsf(a) <= t->release_nm && fabsf(b) <= t->release_nm;
        if (m->stage_ms > 5500) return YZ_TIMEOUT;
        /* 放导轮或收腿期间若重新滑动，冻结两侧角目标，连续停稳后再继续。
         * 滑移和阶段超时保护仍然有效，不因重新等待而复位。 */
        if ((m->stage == YZ_RETRACT || (m->stage == YZ_SETTLE && m->settled)) &&
            (!stopped || m->recheck_stop)) {
            if (!m->recheck_stop) {
                if (field) yz_field_freeze(m,q,cmd);
                else {
                    cmd->capture_legs = true;
                    m->target[0] = q[0];
                    m->target[1] = q[1];
                }
                m->recheck_stop = true;
            }
            m->body.ForwardMps = m->pulley_radps = 0;
            if (dwell(m, stopped, age, 60)) {
                m->recheck_stop = m->dwelling = false;
                m->dwell_ms = 0;
            }
            return YZ_OK;
        }
        switch (m->stage) {
        case YZ_SEEK: {
            together(m, t->home_rad);
            forward = t->crawl_mps;
            pulley = t->pulley_radps;
            const bool turning = tracks_forward(m, fb);
            const bool left = a >= t->contact_nm, right = b >= t->contact_nm;
            /* 先验证双侧空载运转。单侧碰撞、起步即高载均不能触发抬升。 */
            const bool suspicious = (left != right) || (!m->free_running && (left || right)) ||
                                    a <= -t->contact_nm || b <= -t->contact_nm;
            m->load_ms = suspicious ? m->load_ms + delta : 0;
            if (m->load_ms >= t->lag_ms) return YZ_CONTACT;
            if (!m->free_running) {
                if (dwell(m, turning && unloaded, age, 40)) {
                    m->free_running = true;
                    m->dwelling = false;
                    m->dwell_ms = 0;
                }
            } else if (dwell(m, turning && left && right, age, 60)) {
                yz_motion_enter(m, YZ_LIFT);
                /* 接触时的实测角是本次抬升的起点。 */
                if (field) for (unsigned i=0;i<YZ_SIDES;i++) m->field.stroke_peak[i]=-q[i];
            }
            break;
        }
        case YZ_LIFT: {
            forward = t->crawl_mps * 0.6f;
            pulley = t->pulley_radps;
            const bool turning = tracks_forward(m, fb);
            /* 履带失步或暂停后重新起步时保留上一拍受力目标。只锁存一次，
             * 不随下垂刷新基准。恢复当拍仍先检查漂移。 */
            if (field && m->lift_wait_tracks) {
                for (unsigned i=0; i<YZ_SIDES; ++i)
                    if (fabsf(q[i]-m->field.frozen[i]) >= f->hold_drift_rad) return YZ_LOAD;
            }
            if (field && (!turning || age == UINT32_MAX)) {
                if (!m->lift_wait_tracks) yz_field_freeze(m,q,cmd);
                m->lift_wait_tracks = true;
                forward = 0;
            } else {
                m->lift_wait_tracks = false;
                together(m, raised);
            }
            /* 只累计双侧受载且履带正转时的轮程，卸载后空转不能补够 50 mm。
             * 轮程仍会受滑移影响，由操作手独立确认实际承重。 */
            if (turning && age != UINT32_MAX && a >= t->contact_nm && b >= t->contact_nm)
                m->loaded_m += fmaxf(0, measured.ForwardMps) * dt;
            m->loaded_m = fmaxf(0, fminf(m->loaded_m, m->distance_m));
            if (field && !m->lift_wait_tracks && m->loaded_m>=.05f && unloaded && yz_field_load(m,fb))
                m->field.past_edge=true;
            if (field && m->field.past_edge &&
                (m->loaded_m<.05f || !yz_field_load(m,fb))) return YZ_SUPPORT;
            const bool early = (m->loaded_m < 0.05f && unloaded) ||
                               (field && m->field.past_edge && (a>=t->contact_nm || b>=t->contact_nm)) ||
                               a <= -t->contact_nm || b <= -t->contact_nm;
            const bool uneven = (a >= t->contact_nm) != (b >= t->contact_nm);
            m->load_ms = turning && (early || uneven) ? m->load_ms + delta : 0;
            if (m->load_ms >= t->lag_ms) return YZ_CONTACT;
            if (dwell(m, m->loaded_m >= 0.05f && reached(q, raised) && turning &&
                      unloaded && legs_still && (!field || yz_field_load(m,fb)),
                      age, field ? f->hold_ms : 80)) {
                if (field) m->field.load_observed = true;
                yz_motion_enter(m, YZ_CROSS);
            }
            break;
        }
        case YZ_CROSS:
            together(m, raised);
            forward = approach(t, t->transfer_m - m->distance_m);
            if (forward == 0) yz_motion_enter(m, YZ_SETTLE);
            break;
        case YZ_SETTLE:
            /* 驶抵目标点后先保持抬升角，车轮停稳再转到导轮支撑角。 */
            if (!m->settled) {
                together(m, raised);
                if (dwell(m, stopped && reached(q, raised) && legs_still &&
                          (!field || (unloaded && yz_field_load(m,fb))), age, 60)) {
                    m->settled = true;
                    m->dwelling = false;
                    m->dwell_ms = 0;
                }
                break;
            }
            together(m, support);
            if (dwell(m, reached(q, support) && stopped && legs_still &&
                      (!field || (unloaded && yz_field_unloaded(m,fb))), age, 100))
                yz_motion_enter(m, YZ_CONFIRM);
            break;
        case YZ_RETRACT:
            if (field && !m->field.guide_observed) return YZ_SUPPORT;
            together(m, t->home_rad);
            if (dwell(m, reached(q, t->home_rad) && legs_still &&
                      (!field || yz_field_unloaded(m,fb)), age, 60))
                yz_motion_enter(m, YZ_EXIT);
            break;
        case YZ_EXIT:
            together(m, t->home_rad);
            forward = approach(t, exit_travel(m) - m->distance_m);
            if (forward == 0) yz_motion_enter(m, YZ_LEVEL);
            break;
        case YZ_LEVEL:
            together(m, t->home_rad);
            if (dwell(m, reached(q, t->home_rad) && stopped && legs_still, age, 100))
                yz_motion_enter(m, YZ_VERIFY);
            break;
        default: return YZ_INTERLOCK;
        }
    }
    /* 慢动、自动前进及暂停恢复共用加速度上限。暂停和故障在上面直接归零。 */
    const float dv = t->crawl_accel_mps2 * dt;
    const float dw = dv * t->pulley_radps / t->crawl_mps;
    if (track_split(m,fb) || (pulley > m->pulley_radps &&
        (track_ramp_lag(m,fb,0) || track_ramp_lag(m,fb,1)))) {
        pulley = fminf(pulley, m->pulley_radps);
        forward = fminf(forward, m->body.ForwardMps);
    }
    m->body.ForwardMps += limit(forward - m->body.ForwardMps, -dv, dv);
    m->pulley_radps += limit(pulley - m->pulley_radps, -dw, dw);
    cmd->body.ForwardMps = m->body.ForwardMps;
    cmd->pulley_radps[0] = cmd->pulley_radps[1] = m->pulley_radps;
    return YZ_OK;
}

YzStage yz_motion_tick(YzMotion *m, uint32_t now, const YzRadio *r, YzFeedback *fb)
{
    if (!m || m->reason == YZ_CONFIG) return YZ_LOCKED;
    uint32_t delta = now - m->last_ms;
    m->last_ms = now;
    YzCommand cmd = {.stamp_ms = now};
    const YzConfig *cfg = &m->core.cfg;
    bool starting = false;
    if (cfg->field.mode) {
        if (yz_field_guard(m,r,fb,delta)) return m->stage;
        goto active;
    }
    if (!r || !r->valid || now - r->stamp_ms >= YZ_RADIO_TIMEOUT_MS ||
        (unsigned)r->mode > YZ_DOWN || (unsigned)r->height > YZ_DOWN) {
        yz_motion_abort(m, now, YZ_LINK);
        return m->stage;
    }
    bool broken = m->breaks != r->breaks;
    m->breaks = r->breaks;
    if (!r->enabled) {
        m->body = (ChassisVelocity_TypeDef){0};
        m->pulley_radps = 0;
        m->power = (YzPowerReport){0};
        if (m->stage == YZ_FAULT && !newer(r->stamp_ms, m->guard_ms)) return m->stage;
        yz_step(&m->core, now, &cmd, NULL);
        if (fb) fb->dm_trip = fb->wheel_trip = 0;
        m->reason = YZ_OK;
        m->guard_ms = r->stamp_ms;
        yz_motion_enter(m, yz_radio_neutral(r) ? YZ_READY : YZ_LOCKED);
        return m->stage;
    }
    if (m->stage == YZ_FAULT) return m->stage;
    if (broken || !delta || delta > cfg->max_step_ms || m->stage == YZ_LOCKED || !fb) {
        yz_motion_abort(m, now, YZ_INTERLOCK);
        return m->stage;
    }
    if (cfg->wheel_current_only && fb->wheel_trip) {
        yz_motion_abort(m, now, YZ_RX_FAULT);
        return m->stage;
    }
    if (cfg->groups == YZ_ALL && fb->dm_trip) {
        yz_motion_abort(m, now, YZ_DM_FAULT);
        return m->stage;
    }
    /* 启动时未见全部四轮，禁止先发达妙使能。运行中仍由 yz_step 判定掉线。 */
    m->missing_wheels = missing_wheels(m, fb, now);
    if ((m->stage == YZ_READY || m->stage == YZ_STARTING) && m->missing_wheels) {
        yz_motion_abort(m, now, YZ_WHEELS_MISSING);
        return m->stage;
    }
    if (m->stage == YZ_READY) {
        if (!yz_radio_neutral(r) || !newer(r->stamp_ms, m->guard_ms)) {
            yz_motion_abort(m, now, YZ_INTERLOCK);
            return m->stage;
        }
        m->mode = r->mode;
        m->height = r->height;
        if (!reachable(m)) {
            yz_motion_abort(m, now, YZ_NO_LEGS);
            return m->stage;
        }
        yz_motion_enter(m, YZ_STARTING);
        m->stick_events = r->stick_events;
        m->pauses = r->pauses;
        m->guard_ms = now;
    }
    if (r->mode != m->mode || (m->mode == YZ_UP && r->height != m->height)) {
        yz_motion_abort(m, now, YZ_INTERLOCK);
        return m->stage;
    }
    starting = m->stage == YZ_STARTING;
    if (starting) {
        if (!yz_radio_neutral(r) || m->stick_events != r->stick_events ||
            m->pauses != r->pauses) {
            yz_motion_abort(m, now, YZ_INTERLOCK);
            return m->stage;
        }
        if (cfg->groups == YZ_ALL) {
            for (unsigned i = 0; i < YZ_SIDES; ++i) {
                const YzSample *a = &fb->leg[i], *b = &fb->track[i];
                if ((a->valid && now - a->stamp_ms <= cfg->feedback_ms && a->dm_status > 1) ||
                    (b->valid && now - b->stamp_ms <= cfg->feedback_ms && b->dm_status > 1)) {
                    yz_motion_abort(m, now, YZ_DM_FAULT);
                    return m->stage;
                }
            }
        }
        if (!all_ready(m, fb, now)) {
            yz_step(&m->core, now, &cmd, NULL);
            if (now - m->guard_ms >= 500) yz_motion_abort(m, now, YZ_START_TIMEOUT);
            return m->stage;
        }
        yz_motion_enter(m, m->mode == YZ_DOWN ? YZ_DRIVE : (m->mode == YZ_MIDDLE ? YZ_MANUAL : YZ_WAIT));
    }

active:
    cmd.groups = yz_pair(cfg->field.mode) ? YZ_LEGS : cfg->groups;
    float q[2] = {0};
    if (cfg->groups & YZ_LEGS) {
        for (unsigned i = 0; i < YZ_SIDES; ++i) {
            const YzLeg *l = &cfg->leg[i];
            q[i] = (fb->leg[i].position_rad - l->zero_rad) * l->dm.motor.sign;
            if (starting) m->target[i] = q[i];
            if (starting && m->mode != YZ_MIDDLE && fabsf(q[i] - m->tune.home_rad) > 0.025f) {
                yz_motion_abort(m, now, YZ_POSE);
                return m->stage;
            }
        }
        if (fabsf(q[0] - q[1]) > m->tune.skew_rad) {
            yz_motion_abort(m, now, YZ_SKEW);
            return m->stage;
        }
        const YzReason lag = following(m, fb, delta);
        if (lag != YZ_OK) {
            yz_motion_abort(m, now, lag);
            return m->stage;
        }
    }
    if (m->stage == YZ_DRIVE) {
        drive(m, r, (float)delta * 0.001f);
        cmd.body = m->body;
#if YZ_CHASSIS_IMU
        if (cfg->sc_speed) cmd.body.YawRadps += m->imu.trim_radps;
#endif
        together(m, m->tune.home_rad);
    } else {
        YzReason why = yz_pair(cfg->field.mode) ?
            yz_pair_tick(m,r,fb,q,delta,&cmd) : climb(m, r, fb, q, delta, &cmd);
        if (why != YZ_OK) {
            yz_motion_abort(m, now, why);
            return m->stage;
        }
    }
    if (cfg->field.mode && m->stage==YZ_DONE) {
        yz_field_stop(m,true);
        return m->stage;
    }
    if (cfg->field.mode && !yz_field_support(m,q,fb,&cmd)) {
        yz_motion_abort(m,now,YZ_LOAD);
        return m->stage;
    }
    if (cfg->groups == YZ_ALL) sync_legs(m, q, &cmd);
    if (yz_pair(cfg->field.mode))
        for (unsigned i=0; i<2; ++i) cmd.crank_rad[i]=m->target[i];
    if (yz_step(&m->core, now, &cmd, fb) != YZ_RUNNING)
        yz_motion_abort(m, now, YZ_CONTROL);
    else if (!yz_pair(cfg->field.mode) && !cfg->wheel_current_only &&
             !yz_limit_wheels(&m->tune.wheel_power, &m->core, fb,
                              (float)delta * 0.001f, &m->power))
        yz_motion_abort(m, now, YZ_POWER);
    return m->stage;
}
