#include "yz_report.h"
#include "board/yz_calibration.h"
#include <stdio.h>

volatile uint8_t yz_scope_motor;

void yz_report_snapshot(YzReport *r, const YzControl *c)
{
    const YzRadio *rc = &c->radio;
    const unsigned sel = yz_scope_motor;
    const unsigned id = sel && sel <= WHEEL_COUNT ? sel : ((c->ticks/5 - 1) % WHEEL_COUNT) + 1;
    r->status = yz_standalone_status;
    r->axis_id = id;
    r->axis = c->motion.core.wheel_axis[id-1];
    r->imu = c->motion.imu;
    r->link = rc->valid && r->status.ms - rc->stamp_ms < YZ_RADIO_TIMEOUT_MS;
    r->sa = rc->enabled;
    r->sb = rc->sb_position;
    r->sc = rc->height;
    r->sd = rc->proceed;
    r->stick[0] = (int)(rc->forward * 100);
    r->stick[1] = (int)(rc->left * 100);
    r->stick[2] = (int)(rc->yaw * 100);
}

uint16_t yz_report_format(char *line, unsigned size, const YzReport *r, bool detailed)
{
    int n;
    if (detailed) {
        const YzDriveStatus *s = &r->status;
        const YzImu *a = &r->imu;
        float pitch = 0, roll = 0;
        const bool aligned = yz_imu_angles(a, (YzVec3)YZ_IMU_FORWARD, &pitch, &roll);
        n = snprintf(line, size,
            "YZ rtos %s ms=%lu why=%lu rc=%u sa=%u sb=%u sc=%u sd=%u xyw=%d,%d,%d "
            "wheels=%lx trip=%lx rxerr=%lu txerr=%lu peak=%lu depth=%lu drops=%lu\r\n"
            "YZ imu=%u ms=%lu zero=%u yaw_mrad=%ld tilt_mrad=%ld gyro=%ld wheel=%ld "
            "fused=%ld trim=%ld bad=%lu conflict=%lu pr=%u,%ld,%ld\r\n",
            yz_stage_name((YzStage)s->stage), (unsigned long)s->ms, (unsigned long)s->reason,
            r->link, r->sa, r->sb, r->sc, r->sd, (int)r->stick[0], (int)r->stick[1], (int)r->stick[2],
            (unsigned long)s->wheel_mask, (unsigned long)s->trips,
            (unsigned long)s->rx_errors, (unsigned long)s->tx_errors,
            (unsigned long)r->peak_cycles, (unsigned long)r->peak_rx, (unsigned long)r->drops,
            (unsigned)a->mode, (unsigned long)s->ms, (unsigned)a->calibrated,
            (long)(a->heading_rad*1000), (long)(a->tilt_rad*1000),
            (long)(a->gyro_radps*1000), (long)(a->wheel_radps*1000),
            (long)(a->fused_radps*1000), (long)(a->trim_radps*1000),
            (unsigned long)a->rejected, (unsigned long)a->conflicts,
            (unsigned)aligned, (long)(pitch*1000), (long)(roll*1000));
    } else {
        const YzAxis *a = &r->axis;
        if (!r->status.active || !a->active) return 0;
        n = snprintf(line, size,
            "YZ axis=%u ms=%lu e_urad=%ld nom_mradps=%ld ref_mradps=%ld fb_mradps=%ld\r\n",
            (unsigned)r->axis_id, (unsigned long)a->stamp, (long)(a->angle_error * 1e6f),
            (long)(a->nominal * 1000), (long)(a->request * 1000), (long)(a->measured * 1000));
    }
    return n > 0 && (unsigned)n < size ? (uint16_t)n : 0;
}
