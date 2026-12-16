#ifndef YZ_PORT_H
#define YZ_PORT_H

#include "yz_can.h"
#include "3508_Driver.h"
#include "DM_J4310_2EC_Driver.h"
#include "DM_J4340_2EC_Driver.h"

typedef struct {
    M3508_HandleTypeDef wheel[WHEEL_COUNT];
    DMJ4310_HandleTypeDef track[YZ_SIDES];
    DMJ4340_HandleTypeDef leg[YZ_SIDES];
} YzDevices;

typedef struct {
    uint8_t count;
    YzFrame frame[WHEEL_COUNT + 2 * YZ_SIDES];
    bool serial_master_zero; /* MIT 命令串行等待对应的 0 号回复，关停批次不等待 */
} YzPreview;

/* 仅绑定本地驱动句柄并在 RAM 中预览帧。未启动、停止或故障均无待发帧。 */
bool yz_bind(YzDevices *devices, const YzConfig *cfg, CAN_HandleTypeDef *can1,
             CAN_HandleTypeDef *can2);
bool yz_wheel_frames(YzPreview *plan, const YzDevices *dev, const YzConfig *cfg,
                     const int16_t current[WHEEL_COUNT]);
bool yz_dm_header(YzFrame *f, const YzDevices *dev, const YzConfig *cfg, unsigned i, bool leg);
bool yz_preview(YzPreview *view, const YzDevices *devices, const YzChassis *c);
#endif
