#include "board/yz_profile.h"
#include "board/yz_calibration.h"
#include "bench.h"
#include <math.h>

/* 复现 现场四轮试验的固定限值。只有主机测试和独立 SRAM 目标链接此文件。 */
bool bench_init(Bench *b)
{
    *b = (Bench){0};
    YzConfig cfg;
    if (!yz_board_profile(&cfg)) return false;
    cfg.groups = YZ_WHEELS;
    cfg.max_rotor_rpm = 430;
    cfg.wheel_pi.CurrentLimit = CAP;
    cfg.feedback_ms = 6;
    cfg.max_step_ms = 5;
#ifdef YZ_TRIAL_CASCADE
    cfg.loops = (YzCascadeTune){.enabled = true, .wheel = YZ_WHEEL_LOOPS};
#endif
    return yz_init(&b->core, &cfg) == YZ_NEED_STOP;
}

/* 每一帧更新原始行程和独立的串级反馈，不能只在 4 ms 控制拍采一次角度。 */
void bench_sample(Bench *b, unsigned i, uint32_t ms, unsigned angle, int rpm)
{
    if (i >= 4 || angle >= YZ_COUNTS) {
        b->faults |= 4;
        return;
    }
    Wheel *w = &b->w[i];
    const bool armed = b->stage >= WAIT_SA && b->stage < ZERO;
    const uint32_t gap = ms - w->stamp;
    if (b->core.cfg.loops.enabled) {
        YzEncoder *e = &b->encoder[i];
        const uint32_t epoch = e->epoch;
        yz_count_rotor(e, angle, gap, 620);
        if (armed && (!e->valid || e->epoch != epoch)) b->faults |= 2048;
    }
    if (w->n) {
        if (gap > w->gap) w->gap = gap;
        if (gap > 5 && armed) b->faults |= 8;
        w->travel += ((angle - w->angle + 4096) & 8191) - 4096;
    }
    ++w->n;
    w->stamp = ms;
    w->angle = angle;
    w->rpm = rpm;
}
static bool sane(const Wheel *w, uint32_t now)
{
    return w->n >= 50 && now - w->stamp <= 5 && w->angle < 8192 && w->temp > 0 && w->temp < 55;
}
static bool still(const Bench *b, uint32_t now)
{
    for (unsigned i = 0; i < 4; ++i) {
        const Wheel *w = &b->w[i];
        if (!sane(w, now) || w->rpm > 12 || w->rpm < -12 || w->current > 350 || w->current < -350)
            return false;
    }
    return true;
}
static bool switches(const YzRadio *r)
{
    return r->mode == YZ_DOWN && r->height == YZ_DOWN && !r->proceed && !r->sd_transition;
}
static void enter(Bench *b, uint32_t now, unsigned stage)
{
    b->since = now;
    b->stage = stage;
    b->cmd = 0;
    b->push_ms = b->neutral_ms = 0;
    for (unsigned i = 0; i < 4; ++i)
        b->amps[i] = 0;
}
void finish(Bench *b, uint32_t now, enum Reason why)
{
    b->cmd = 0;
    if (b->stage >= ZERO) return;
    b->ended = now;
    b->reason = why;
    enter(b, now, ZERO);
}
/* 将两路有符号电流按高字节在前打包到一个小端邮箱寄存器。 */
uint32_t pair(int x, int y)
{
    if (x > CAP || x < -CAP || y > CAP || y < -CAP) return 0;
    uint32_t a = (uint16_t)x, c = (uint16_t)y;
    return (a >> 8) | ((a & 255) << 8) | ((c >> 8) << 16) | ((c & 255) << 24);
}
static int intent(const YzRadio *r, float threshold)
{
    if (fabsf(r->left) > .30f || fabsf(r->extend) > .30f) return 0;
    if (fabsf(r->forward) > threshold && fabsf(r->yaw) < .1f) return r->forward > 0 ? 1 : 2;
    if (fabsf(r->yaw) > threshold && fabsf(r->forward) < .1f) return r->yaw > 0 ? 3 : 4;
    return 0;
}
static int direction_sign(int dir, unsigned i)
{
    int forward = (i == 0 || i == 3) ? -1 : 1;
    return dir == 1 ? forward : dir == 2 ? -forward : dir == 3 ? -1 : 1;
}
/* 1 ms 处理联锁，4 ms 更新电流。request 仅打开等待 SA 的窗口。每次
 * 新动作须重新经过静止、回中、方向确认。LOCK 后没有软件内的重启路径。 */
void bench_step(Bench *b, uint32_t now, bool request)
{
    const YzRadio *r = &b->radio;
    const bool fresh = r->valid && now - r->stamp_ms < 45;
    const bool neutral = fresh && switches(r) && yz_radio_neutral(r) && still(b, now) && !b->faults;
    b->eligible = false;
    if (b->stage == LOCK || b->stage == ZERO) {
        b->cmd = 0;
        if (b->stage == ZERO && now - b->since >= 1100) enter(b, now, LOCK);
        return;
    }
    if (b->stage == PASSIVE || b->stage == WAIT_LOW) {
        if (!neutral || r->enabled || r->lost != b->last_loss || r->breaks != b->last_break) {
            b->ready_ms = 0;
            b->last_loss = r->lost;
            b->last_break = r->breaks;
            enter(b, now, PASSIVE);
        } else if (b->stage == PASSIVE)
            enter(b, now, WAIT_LOW);
        else {
            b->ready_ms = now - b->since;
            b->eligible = b->ready_ms >= 600;
            if (request && b->eligible && !b->fired_once) {
                b->request = now;
                enter(b, now, WAIT_SA);
            }
        }
        return;
    }
    if (b->faults) {
        finish(b, now, BUS);
        return;
    }
    if (now - b->request > 120000) {
        finish(b, now, TIMEOUT);
        return;
    }
    if (!r->valid || r->breaks != b->last_break) {
        finish(b, now, LINK);
        return;
    }
    if (!switches(r)) {
        finish(b, now, SWITCH);
        return;
    }
    if (b->stage == WAIT_SA) {
        if (now - r->stamp_ms >= 100 || !still(b, now)) {
            finish(b, now, NO_RC);
            return;
        }
        if (!yz_radio_neutral(r)) {
            finish(b, now, SWITCH);
            return;
        }
        b->last_loss = r->lost;
        if (r->enabled && fresh) enter(b, now, NEUTRAL);
        return;
    }
    if (!r->enabled || !fresh) {
        finish(b, now, NO_RC);
        return;
    }
    for (unsigned i = 0; i < 4; ++i) {
        const Wheel *w = &b->w[i];
        if (!sane(w, now)) {
            finish(b, now, FEEDBACK);
            return;
        }
        if (w->rpm > 620 || w->rpm < -620) {
            finish(b, now, OVER_SPEED);
            return;
        }
        if (w->current > 1650 || w->current < -1650) {
            finish(b, now, CURRENT);
            return;
        }
    }
    if (b->stage == NEUTRAL) {
        if (!neutral)
            b->neutral_ms = 0;
        else if (!b->neutral_ms)
            b->neutral_ms = now;
        else if (now - b->neutral_ms >= (b->cycles ? 150u : 350u))
            enter(b, now, TRIGGER);
        return;
    }
    if (b->stage == TRIGGER) {
        int next = intent(r, .20f);
        if (!still(b, now) || !next) {
            b->push_ms = 0;
            return;
        }
        if (!b->push_ms || next != b->intents) {
            b->push_ms = r->stamp_ms;
            b->intents = next;
            return;
        }
        if (r->stamp_ms - b->push_ms < 26) return;
        if (b->cycles >= 6) {
            finish(b, now, LIMIT);
            return;
        }
        if (yz_step(&b->core, now, &(YzCommand){.stamp_ms = now}, NULL) != YZ_IDLE) {
            finish(b, now, HARDWARE);
            return;
        }
        enter(b, now, RUN);
        b->fired_once = true;
        b->fired = b->last_update = now;
        ++b->cycles;
        b->direction = next;
        b->start_angle = b->w[0].travel;
        b->last_loss = r->lost;
        for (unsigned i = 0; i < 4; ++i)
            b->base[i] = b->w[i].travel;
        return;
    }
    if (b->stage != RUN || !b->fired_once || !b->cycles) {
        finish(b, now, HARDWARE);
        return;
    }
    uint32_t age = now - b->fired;
    if (age >= RUN_MS || intent(r, .07f) != b->direction || r->lost - b->last_loss > 1) {
        if (b->cycles >= 6)
            finish(b, now, NORMAL);
        else
            enter(b, now, NEUTRAL);
        return;
    }
    for (unsigned i = 0; i < 4; ++i) {
        int sign = direction_sign(b->direction, i);
        int32_t d = (int32_t)(b->w[i].travel - b->base[i]) * sign;
        if (d < -600 || sign * b->w[i].rpm < -90) {
            finish(b, now, WRONG_WAY);
            return;
        }
        if (d > 100000) {
            finish(b, now, ANGLE);
            return;
        }
        if (age > 650 && d < 180) {
            finish(b, now, NO_RESPONSE);
            return;
        }
    }
    uint32_t dt = now - b->last_update;
    if (dt > 5) {
        finish(b, now, LATE);
        return;
    }
    if (dt < PERIOD) return;
    b->last_update = now;
    YzCommand c = {.groups = YZ_WHEELS, .stamp_ms = now};
    float ramp = fminf(1.f, age / 200.f);
    if (b->direction <= 2)
        c.body.ForwardMps = r->forward * .18f * ramp;
    else
        c.body.YawRadps = r->yaw * .40f * ramp;
    YzFeedback fb = {0};
    for (unsigned i = 0; i < 4; ++i) {
        fb.wheel[i] = (YzSample){.stamp_ms = b->w[i].stamp, .speed = b->w[i].rpm, .valid = true};
        fb.encoder[i] = b->encoder[i];
    }
    if (yz_step(&b->core, now, &c, &fb) != YZ_RUNNING) {
        finish(b, now, b->core.state == YZ_ANGLE_FAULT ? ANGLE : HARDWARE);
        return;
    }
    for (unsigned i = 0; i < 4; ++i) {
        const int sign = direction_sign(b->direction, i);
        const int cur = b->core.out.current[i];
        if (cur > CAP || cur < -CAP || b->core.out.rotor_rpm[i] * sign < 0 ||
            fabsf(b->core.out.rotor_rpm[i]) > 431) {
            finish(b, now, LIMIT);
            return;
        }
        b->amps[i] = cur * sign > 0 ? cur : 0;
        if (fabsf(b->core.out.rotor_rpm[i]) > 2 &&
            !Chassis_SpeedControl_ApplyOutputFeedback(&b->core.pi[i], b->amps[i], .001f * dt)) {
            finish(b, now, LIMIT);
            return;
        }
    }
    b->cmd = b->amps[0];
}
