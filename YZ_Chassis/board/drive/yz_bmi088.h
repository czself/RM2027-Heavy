#ifndef YZ_BMI088_H
#define YZ_BMI088_H

#include "motion/yz_imu.h"

/* 一次事务内保持片选，接收数据原地覆盖发送缓冲区。true 选择 PB0。 */
typedef struct {
    bool (*transfer)(bool gyro, uint8_t *bytes, unsigned size);
    void (*delay_ms)(uint32_t ms);
} YzBmiBus;

typedef enum {
    YZ_BMI_NONE, YZ_BMI_NO_ID, YZ_BMI_RESET, YZ_BMI_CONFIG, YZ_BMI_NO_EDGE,
    YZ_BMI_IO, YZ_BMI_STATUS, YZ_BMI_OK
} YzBmiResult;

YzBmiResult yz_bmi_init(const YzBmiBus *bus);
YzBmiResult yz_bmi_read(const YzBmiBus *bus, bool new_edge, uint32_t now, YzImuSample *out);

/* C 板入口。仅在启动阶段等待稳定，运行中每次最多读取一组样本。 */
void yz_board_imu_init(void);
bool yz_board_imu_read(uint32_t now, YzImuSample *out);
#endif
