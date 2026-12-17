#ifndef YZ_RUNTIME_H
#define YZ_RUNTIME_H

#include "app/yz_control.h"

enum { YZ_RX_DEPTH = 32 };
typedef struct {
    uint32_t services, cycles, late_ms, worst_cycles, max_rx_depth, rx_overruns;
    uint32_t imu_reads, imu_errors, reports, report_drops;
    uint32_t control_free_words, imu_free_words, report_free_words;
} YzRuntimeStatus;

extern volatile YzRuntimeStatus yz_runtime_status;
void yz_runtime_start(CAN_HandleTypeDef *can1, CAN_HandleTypeDef *can2);
void yz_rx_from_isr(const YzRxFrame *item);
void yz_rx_error_from_isr(void);
#endif
