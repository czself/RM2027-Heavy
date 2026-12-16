#ifndef YZ_POWER_H
#define YZ_POWER_H

#include "yz_chassis.h"

#define YZ_RMUL_WHEEL_W 50.0f

/* 四轮电功率拟合。x = |电流原始给定| / 1000，v = |转子 rpm| / 1000。
 * P = idle + Σ (motion*x*v + copper*x²)。制动不抵扣，全车静耗仅计一次。
 * 这是一项预测约束。未接入总线实测功率，不能用它证明实车达标。 */
typedef struct {
    float budget_w, idle_w, motion_w, copper_w;
} YzPowerModel;

typedef struct {
    float requested_w, estimated_w, scale;
} YzPowerReport;

bool yz_power_valid(const YzPowerModel *model);
bool yz_limit_wheels(const YzPowerModel *model, YzChassis *c, const YzFeedback *fb,
                     float dt, YzPowerReport *report);
#endif
