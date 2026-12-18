#include "can.h"
#include "usart.h"
#include "yz_clock.h"
#include "yz_port.h"
#include "yz_profile.h"
#include <stdio.h>

#ifdef YZ_DRIVE_BOARD
#include "drive/yz_io.h"
#include "drive/yz_settings.h"
#if YZ_FIELD_BOARD
#include "drive/yz_record.h"
#endif
#if YZ_CHASSIS_IMU
#include "drive/yz_bmi088.h"
#include "yz_calibration.h"
#endif
static YzMotion motion;
static YzRadio radio;
static bool calibrated;
static uint32_t tx_errors;
static YzChassis *const chassis = &motion.core;
/* 0 轮询，1..8 固定观测某台电机。只影响串口输出。 */
volatile uint8_t yz_scope_motor;
#if YZ_STANDALONE_WHEELS
/* 可在断开电机电源时读回启动情况。主循环从不读取此结构作为授权。 */
volatile struct {
    uint32_t ms, initialized, groups, cascade, stage, reason, wheel_mask;
    uint32_t radio_frames, active, trips, tx_errors;
    uint32_t rejected_angles[WHEEL_COUNT];
    uint32_t last_fault_ms, last_reason, last_axis, last_stalled;
} yz_standalone_status;
#endif
#else
static YzChassis observer;
static YzChassis *const chassis = &observer;
#endif
static YzDevices devices;
static YzFeedback feedback;
/* 调试器可观察预览和最近出现过的总线地址。 */
volatile YzPreview yz_last_preview;
typedef struct {
    uint32_t count, last_ms;
    uint8_t dm_id;
    YzFrame last;
} Seen;
static Seen seen[2][16];
static uint32_t dropped[2], errors[2];

void Error_Handler(void)
{
    __disable_irq();
    for (;;) {}
}

static bool active_bus(uint8_t bus)
{
#ifdef YZ_DRIVE_BOARD
    if (!calibrated) return false;
    const YzConfig *cfg = &chassis->cfg;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
        if (cfg->wheel[i].bus == bus) return true;
    if (cfg->groups == YZ_ALL)
        for (unsigned i = 0; i < YZ_SIDES; ++i)
            if (cfg->track[i].motor.bus == bus || cfg->leg[i].dm.motor.bus == bus) return true;
#else
    (void)bus;
#endif
    return false;
}

static void start_bus(CAN_HandleTypeDef *can, uint32_t bank)
{
    const bool tx = active_bus(bank == 0 ? 1 : 2);
    can->Init.Mode = tx ? CAN_MODE_NORMAL : CAN_MODE_SILENT;
    can->Init.AutoRetransmission = tx ? ENABLE : DISABLE;
#if YZ_FIELD_BOARD
    if (chassis->cfg.field.mode) can->Init.AutoRetransmission = DISABLE;
#endif
#if YZ_STANDALONE_WHEELS
    can->Init.AutoBusOff = tx ? ENABLE : DISABLE;
#endif
    CAN_FilterTypeDef filter = {
        .FilterBank = bank, .SlaveStartFilterBank = 14,
        .FilterMode = CAN_FILTERMODE_IDMASK, .FilterScale = CAN_FILTERSCALE_32BIT,
        .FilterFIFOAssignment = CAN_FILTER_FIFO0, .FilterActivation = ENABLE,
        .FilterMaskIdLow = 6 /* IDE=0, RTR=0 */
    };
    if (HAL_CAN_Init(can) != HAL_OK ||
        HAL_CAN_ConfigFilter(can, &filter) != HAL_OK ||
        HAL_CAN_Start(can) != HAL_OK) Error_Handler();
}

static void observe(const YzFrame *f, uint32_t now)
{
    const unsigned b = f->bus - 1;
    const uint8_t dm_id = yz_observed_dm(&chassis->cfg, f);
    for (unsigned i = 0; i < 16; ++i) {
        Seen *s = &seen[b][i];
        if (s->count && (s->last.id != f->id || s->dm_id != dm_id)) continue;
        s->dm_id = dm_id;
        s->last = *f;
        s->last_ms = now;
        if (s->count != UINT32_MAX) ++s->count;
        return;
    }
    ++dropped[b];
}

/* 同一主循环读取两路 FIFO 和执行控制，防止中断与控制周期间读到半帧。 */
static void drain(CAN_HandleTypeDef *can, uint8_t bus)
{
    if (__HAL_CAN_GET_FLAG(can, CAN_FLAG_FOV0)) {
        __HAL_CAN_CLEAR_FLAG(can, CAN_FLAG_FOV0);
        ++errors[bus - 1];
    }
    for (unsigned n = 0; n < 3 && HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0); ++n) {
        CAN_RxHeaderTypeDef h;
        YzFrame f = {.bus = bus};
        if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &h, f.data) != HAL_OK) {
            ++errors[bus - 1];
            break;
        }
        if (h.IDE != CAN_ID_STD || h.RTR != CAN_RTR_DATA || h.DLC > 8) {
#if YZ_FIELD_BOARD
            if (calibrated && chassis->cfg.field.mode && bus==1) ++errors[0];
#endif
            continue;
        }
        f.id = (uint16_t)h.StdId;
        f.dlc = (uint8_t)h.DLC;
        uint32_t now = HAL_GetTick();
        observe(&f, now);
#if YZ_FIELD_BOARD
        if (calibrated && chassis->cfg.field.mode && bus==1) {
            if (f.id==0) {
                const YzReason why=yz_io_dm_reply(&f,now);
                if (why!=YZ_OK) {
                    yz_io_cancel();
                    yz_motion_abort(&motion,now,why);
                }
                continue;
            }
            if (f.id<0x201 || f.id>0x204 || f.dlc!=8) {
                ++errors[0];
                continue;
            }
        }
#endif
        if (!yz_receive(chassis, &feedback, &f, now)) continue;
#ifdef YZ_DRIVE_BOARD
        yz_io_feedback(&f);
#endif
    }
}

/* UART1 每次最多写一个字节，轮询时不等待发送完成。 */
static void diagnostics(uint32_t now)
{
    static char line[208];
    static unsigned pos, cursor;
#ifdef YZ_DRIVE_BOARD
    static bool show_radio;
#endif
    static uint32_t last;
    if (line[pos]) {
        if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TXE))
            huart1.Instance->DR = (uint8_t)line[pos++];
        return;
    }
    if (now - last < 200) {
#if YZ_CHASSIS_IMU
        static uint32_t last_imu;
        if (now - last_imu >= 200) {
            const YzImu *a = &motion.imu;
            float pitch = 0, roll = 0;
            const bool aligned = yz_imu_angles(a, (YzVec3)YZ_IMU_FORWARD, &pitch, &roll);
            pos = 0;
            last_imu = now;
            snprintf(line, sizeof line,
                "YZ imu=%u ms=%lu zero=%u yaw_mrad=%ld tilt_mrad=%ld gyro=%ld wheel=%ld "
                "fused=%ld trim=%ld bad=%lu conflict=%lu pr=%u,%ld,%ld\r\n",
                (unsigned)a->mode, (unsigned long)now, (unsigned)a->calibrated,
                (long)(1000*a->heading_rad), (long)(1000*a->tilt_rad),
                (long)(1000*a->gyro_radps), (long)(1000*a->wheel_radps),
                (long)(1000*a->fused_radps), (long)(1000*a->trim_radps),
                (unsigned long)a->rejected, (unsigned long)a->conflicts,
                (unsigned)aligned, (long)(1000*pitch), (long)(1000*roll));
            return;
        }
#endif
#ifdef YZ_DRIVE_BOARD
        static unsigned next_axis;
        static uint32_t last_axis;
        if (!calibrated || !chassis->cfg.loops.enabled || !chassis->out.active ||
            now - last_axis < 20) return;
        const unsigned count = chassis->out.active == YZ_ALL ? 8 : 4;
        unsigned id = yz_scope_motor;
        if (!id || id > count) id = next_axis++ % count + 1;
        const YzAxis *a = id <= 4 ? &chassis->wheel_axis[id - 1] :
                          id <= 6 ? &chassis->track_axis[id - 5] : &chassis->leg_axis[id - 7];
        if (!a->active) return;
        pos = 0;
        last_axis = now;
        snprintf(line, sizeof line,
                 "YZ axis=%u ms=%lu e_urad=%ld nom_mradps=%ld ref_mradps=%ld fb_mradps=%ld\r\n",
                 id, (unsigned long)a->stamp, (long)(a->angle_error * 1e6f),
                 (long)(a->nominal * 1000), (long)(a->request * 1000),
                 (long)(a->measured * 1000));
#endif
        return;
    }
    last = now;
    pos = 0;
#ifdef YZ_DRIVE_BOARD
    if (calibrated || (show_radio = !show_radio)) {
        snprintf(line, sizeof line,
            "YZ tx=%u %s why=%u core=%u rc=%u sa=%u sb=%u sc=%u sd=%u xyw=%d,%d,%d leg=%d "
#if YZ_STANDALONE_WHEELS
            "trip=%lx "
#else
            "mW=%lu "
#endif
            "dm=0x%02x lag=%u angle=%u miss=%x err=%lu\r\n",
            (unsigned)calibrated, yz_stage_name(motion.stage), (unsigned)motion.reason,
            (unsigned)chassis->state,
            (unsigned)(radio.valid && now - radio.stamp_ms < YZ_RADIO_TIMEOUT_MS),
            (unsigned)radio.enabled, (unsigned)radio.mode, (unsigned)radio.height,
            (unsigned)radio.proceed, (int)(radio.forward * 100), (int)(radio.left * 100),
            (int)(radio.yaw * 100), (int)(radio.extend * 100),
#if YZ_STANDALONE_WHEELS
            (unsigned long)feedback.wheel_trip,
#else
            (unsigned long)(motion.power.estimated_w * 1000),
#endif
            (unsigned)feedback.dm_trip, (unsigned)motion.lagged_dm,
            (unsigned)chassis->angle_fault_id,
            (unsigned)motion.missing_wheels, (unsigned long)tx_errors);
        return;
    }
#endif
    for (unsigned i = 0; i < 32; ++i) {
        unsigned slot = cursor++ % 32;
        const Seen *s = &seen[slot / 16][slot % 16];
        if (!s->count) continue;
        char hex[17] = {0};
        const char *digits = "0123456789abcdef";
        for (unsigned j = 0; j < s->last.dlc; ++j) {
            hex[2*j] = digits[s->last.data[j] >> 4];
            hex[2*j+1] = digits[s->last.data[j] & 15];
        }
        snprintf(line, sizeof line,
            "YZ RX-only state=%u can=%u id=0x%03x dm=%u dlc=%u data=%s n=%lu age=%lu err=%lu full=%lu preview=%u\r\n",
            (unsigned)chassis->state, (unsigned)s->last.bus, (unsigned)s->last.id,
            (unsigned)s->dm_id, (unsigned)s->last.dlc, hex, (unsigned long)s->count,
            (unsigned long)(now - s->last_ms),
            (unsigned long)errors[slot / 16], (unsigned long)dropped[slot / 16],
            (unsigned)yz_last_preview.count);
        return;
    }
    snprintf(line, sizeof line, "YZ RX-only state=%u waiting for CAN1/CAN2\r\n",
             (unsigned)chassis->state);
}

#ifdef YZ_DRIVE_BOARD
static void cancel_batch(uint32_t now, YzReason why)
{
    yz_io_cancel();
    if (why == YZ_TRANSPORT) ++tx_errors;
    yz_motion_abort(&motion, now, why);
    yz_last_preview = (YzPreview){0};
}

static void submit_outputs(uint32_t now)
{
#if YZ_STANDALONE_WHEELS
    uint32_t mask = 0;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
        if (feedback.wheel[i].valid && now - feedback.wheel[i].stamp_ms <= chassis->cfg.feedback_ms)
            mask |= 1u << i;
    yz_standalone_status.ms = now;
    yz_standalone_status.stage = motion.stage;
    yz_standalone_status.reason = motion.reason;
    yz_standalone_status.wheel_mask = mask;
    yz_standalone_status.radio_frames = radio.good;
    yz_standalone_status.active = chassis->out.active;
    yz_standalone_status.trips = feedback.wheel_trip;
    yz_standalone_status.tx_errors = tx_errors;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
        yz_standalone_status.rejected_angles[i] = feedback.rejected_angles[i];
    if (motion.stage == YZ_FAULT && (motion.reason == YZ_CONTROL || motion.reason == YZ_RX_FAULT)
        && yz_standalone_status.last_fault_ms != motion.guard_ms) {
        yz_standalone_status.last_fault_ms = motion.guard_ms;
        yz_standalone_status.last_reason = motion.reason;
        yz_standalone_status.last_axis = chassis->angle_fault_id;
        yz_standalone_status.last_stalled = chassis->stalled_id;
    }
    /* C 板可先上电。无应答节点时不循环重发。部分掉线时仍发送四轮零电流。 */
    if (!mask || __HAL_CAN_GET_FLAG(&hcan1, CAN_FLAG_BOF)) {
        yz_last_preview = (YzPreview){0};
        return;
    }
#endif
    YzPreview batch;
    if (!yz_motion_frames(&batch, &devices, &motion) || !yz_io_queue(&batch))
        cancel_batch(now, YZ_TRANSPORT);
    else yz_last_preview = batch;
}
#endif

int main(void)
{
    HAL_Init();
    yz_clock_init();
#if YZ_CHASSIS_IMU
    yz_board_imu_init();
#endif
    MX_USART1_UART_Init();
    MX_CAN1_Init();
    MX_CAN2_Init();
    YzConfig cfg;
#ifdef YZ_DRIVE_BOARD
    YzTuning tune;
    if (!yz_drive_profile(&cfg, &tune) || !yz_io_init()) Error_Handler();
    calibrated = yz_motion_init(&motion, &cfg, &tune) &&
                 yz_bind(&devices, &cfg, &hcan1, &hcan2);
#if YZ_FIELD_BOARD
    if (calibrated && cfg.field.mode)
        calibrated=yz_io_bind_field(&motion,&feedback);
#endif
#if YZ_STANDALONE_WHEELS
    yz_standalone_status.initialized = calibrated;
    yz_standalone_status.groups = cfg.groups;
    yz_standalone_status.cascade = cfg.loops.enabled;
#endif
#else
    if (!yz_board_profile(&cfg)) Error_Handler();
    if (yz_init(chassis, &cfg) == YZ_NEED_STOP &&
        !yz_bind(&devices, &cfg, &hcan1, &hcan2)) Error_Handler();
    YzCommand cmd = {0};
    bool received = false;
#endif
    start_bus(&hcan1, 0);
    start_bus(&hcan2, 14);
    uint32_t last = HAL_GetTick();
    for (;;) {
#ifdef YZ_DRIVE_BOARD
        const uint32_t e1 = errors[0], e2 = errors[1];
#endif
        drain(&hcan1, 1);
        drain(&hcan2, 2);
        uint32_t now = HAL_GetTick();
#ifdef YZ_DRIVE_BOARD
        const bool due = now - last >= YZ_TICK_MS;
        if (calibrated) {
#if YZ_STANDALONE_WHEELS || YZ_FIELD_BOARD
            if (__HAL_CAN_GET_FLAG(&hcan1, CAN_FLAG_BOF) &&
                (yz_io_busy() || motion.stage == YZ_STARTING || chassis->state == YZ_RUNNING ||
                 motion.stage == YZ_PREFLIGHT || motion.field.engaged))
                cancel_batch(now, YZ_TRANSPORT);
#endif
            const bool rx_fault = (e1 != errors[0] && active_bus(1)) ||
                                  (e2 != errors[1] && active_bus(2));
            if (rx_fault && (motion.stage == YZ_STARTING || chassis->state == YZ_RUNNING ||
                             motion.stage == YZ_PREFLIGHT || motion.field.engaged))
                cancel_batch(now, YZ_RX_FAULT);
            YzReason why = yz_io_poll(!due, &motion, &feedback);
            if (why != YZ_OK) cancel_batch(now, why);
        }
        if (due) {
#if YZ_CHASSIS_IMU
            YzImuSample sample;
            const bool new_imu = yz_board_imu_read(now, &sample);
#endif
            yz_io_read(&radio);
            now = HAL_GetTick();
            last = now;
            if (calibrated) {
                if (yz_io_busy()) cancel_batch(now, YZ_TRANSPORT);
#if YZ_CHASSIS_IMU
                yz_motion_imu(&motion, now, new_imu ? &sample : NULL, &radio, &feedback);
#endif
                yz_motion_tick(&motion, now, &radio, &feedback);
#if YZ_FIELD_BOARD
                if (cfg.field.mode)
                    yz_record_tick(&motion,&feedback,DWT->CYCCNT,yz_io_longest_us());
#endif
                submit_outputs(now);
#if YZ_DAP_KEYBOARD
                yz_io_report(&motion);
#endif
            }
        }
#else
        if (now != last) {
            YzCommand next = {0};
            if (yz_board_input(&next)) {
                cmd = next;
                received = true;
            }
            now = HAL_GetTick();
            last = now;
            yz_step(chassis, now, received ? &cmd : NULL, &feedback);
            YzPreview view;
            yz_preview(&view, &devices, chassis);
            yz_last_preview = view;
        }
#endif
        diagnostics(now);
    }
}
