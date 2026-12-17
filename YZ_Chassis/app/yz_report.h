#ifndef YZ_REPORT_H
#define YZ_REPORT_H
#include "yz_control.h"

enum { YZ_REPORT_BYTES = 416 };

/* 按值传递，不将控制任务中的指针交给串口任务。 */
typedef struct {
    YzDriveStatus status;
    YzImu imu;
    YzAxis axis;
    uint32_t axis_id, peak_cycles, peak_rx, drops;
    int32_t stick[3];
    unsigned sa, sb, sc, sd, link;
} YzReport;

extern volatile uint8_t yz_scope_motor;
void yz_report_snapshot(YzReport *report, const YzControl *c);
uint16_t yz_report_format(char *line, unsigned size, const YzReport *report, bool detailed);
#endif
