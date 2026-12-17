#include "yz_control.h"
#include "board/drive/yz_io.h"
#include "board/drive/yz_settings.h"

#if !YZ_STANDALONE_WHEELS || !YZ_CHASSIS_IMU || YZ_DAP_KEYBOARD
#error "R5 requires the four-wheel ET08 and BMI088 profile"
#endif

volatile YzDriveStatus yz_standalone_status;
volatile YzPreview yz_last_preview;

bool yz_control_init(YzControl *c, CAN_HandleTypeDef *can1, CAN_HandleTypeDef *can2)
{
    YzConfig cfg;
    YzTuning tuning;
    *c = (YzControl){0};
    return yz_drive_profile(&cfg, &tuning) && cfg.groups == YZ_WHEELS &&
           cfg.sc_speed && cfg.wheel_current_only && cfg.loops.enabled &&
           yz_motion_init(&c->motion, &cfg, &tuning) &&
           yz_bind(&c->devices, &cfg, can1, can2);
}

void yz_control_receive(YzControl *c, const YzRxFrame *item)
{
    /* 在途帧保留中断时刻，积压期间不可给旧角度续期。 */
    if (yz_receive(&c->motion.core, &c->feedback, &item->frame, item->received_ms))
        yz_io_feedback(&item->frame);
}

static void cancel(YzControl *c, uint32_t now, YzReason why)
{
    yz_io_cancel();
    if (why == YZ_TRANSPORT) ++c->tx_errors;
    yz_motion_abort(&c->motion, now, why);
    yz_last_preview = (YzPreview){0};
}

static void check_rx(YzControl *c, uint32_t now, uint32_t errors, bool bus_off)
{
    const bool active = c->motion.stage == YZ_STARTING || c->motion.core.state == YZ_RUNNING;
    if (bus_off && (active || yz_io_busy())) cancel(c, now, YZ_TRANSPORT);
    else if (active && errors != c->rx_errors) cancel(c, now, YZ_RX_FAULT);
    c->rx_errors = errors;
}

bool yz_control_poll(YzControl *c, uint32_t now, uint32_t rx_errors, bool bus_off)
{
    check_rx(c, now, rx_errors, bus_off);
    const bool due = now - c->last_ms >= YZ_TICK_MS;
    const YzReason why = yz_io_poll(!due, &c->motion, &c->feedback);
    if (why != YZ_OK) cancel(c, now, why);
    return due;
}

void yz_control_step(YzControl *c, uint32_t now, const YzRadio *radio, const YzImuSample *imu)
{
    /* 过期的周期不会补发。时间差仍交给原有运动控制器核验。 */
    c->last_ms = now;
    ++c->ticks;
    if (yz_io_busy()) cancel(c, now, YZ_TRANSPORT);
    c->radio = *radio;
    yz_motion_imu(&c->motion, now, imu, &c->radio, &c->feedback);
    yz_motion_tick(&c->motion, now, &c->radio, &c->feedback);
}

static uint32_t wheel_mask(const YzControl *c, uint32_t now)
{
    uint32_t mask = 0;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        const YzSample *s = &c->feedback.wheel[i];
        if (s->valid && now - s->stamp_ms <= c->motion.core.cfg.feedback_ms)
            mask |= 1u << i;
    }
    return mask;
}

static void status(YzControl *c, uint32_t now, uint32_t mask)
{
    const YzMotion *m = &c->motion;
    if (m->stage == YZ_FAULT && (m->reason == YZ_CONTROL || m->reason == YZ_RX_FAULT)
        && c->last_fault_ms != m->guard_ms) {
        c->last_fault_ms = m->guard_ms;
        c->last_reason = m->reason;
        c->last_axis = m->core.angle_fault_id;
        c->last_stalled = m->core.stalled_id;
    }
    YzDriveStatus s = {.ms = now, .initialized = 1, .groups = m->core.cfg.groups,
        .cascade = m->core.cfg.loops.enabled, .stage = m->stage, .reason = m->reason,
        .wheel_mask = mask, .radio_frames = c->radio.good, .active = m->core.out.active,
        .trips = c->feedback.wheel_trip, .tx_errors = c->tx_errors,
        .last_fault_ms = c->last_fault_ms, .last_reason = c->last_reason,
        .last_axis = c->last_axis, .last_stalled = c->last_stalled,
        .ticks = c->ticks, .rx_errors = c->rx_errors, .imu_mode = m->imu.mode};
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
        s.rejected_angles[i] = c->feedback.rejected_angles[i];
    yz_standalone_status = s;
}

void yz_control_commit(YzControl *c, uint32_t now, uint32_t rx_errors, bool bus_off)
{
    /* 运算时新到的帧已由控制任务再次排空。在实际入邮箱前复核遥控和反馈。 */
    check_rx(c, now, rx_errors, bus_off);
    const uint32_t mask = wheel_mask(c, now);
    if (now - c->last_ms >= YZ_TICK_MS) {
        cancel(c, now, YZ_TRANSPORT);
    } else if (!mask || bus_off) {
        yz_last_preview = (YzPreview){0};
    } else {
        YzPreview batch;
        if (!yz_motion_frames(&batch, &c->devices, &c->motion) || !yz_io_queue(&batch)) {
            cancel(c, now, YZ_TRANSPORT);
        } else {
            const YzReason why = yz_io_poll(true, &c->motion, &c->feedback);
            if (why != YZ_OK) cancel(c, now, why);
            else yz_last_preview = batch;
        }
    }
    status(c, now, mask);
}
