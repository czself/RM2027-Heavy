#include "MecanumWheel.h"
#include <math.h>
#include <stddef.h>

/**
 * @brief 正逆解共用的几何检查，排除空指针、非有限尺寸、零半径和非正轮距。
 */
static bool ValidGeometry(const MecanumWheel_InitTypeDef *g)
{
  return g != NULL && isfinite(g->WheelRadiusM) && g->WheelRadiusM > 0.0f &&
         isfinite(g->WheelbaseM) && g->WheelbaseM > 0.0f &&
         isfinite(g->TrackWidthM) && g->TrackWidthM > 0.0f;
}

/**
  * @brief  逆解，将车体速度投影到四轮并除以车轮半径。
  * @param  geometry 实测底盘几何参数。
  * @param  velocity 底盘中心的车体系速度。
  * @param  wheels 接收四轮输出轴转速。
  * @retval true 成功；false 参数无效或结果溢出，输出保留原值。
  */
bool MecanumWheel_Inverse(const MecanumWheel_InitTypeDef *geometry,
                  const ChassisVelocity_TypeDef *velocity, WheelSpeed_TypeDef *wheels)
{
  if (!ValidGeometry(geometry) || velocity == NULL || wheels == NULL)
  {
    return false;
  }
  float x = velocity->ForwardMps;
  float y = velocity->LeftMps;
  /* 轴距和轮距传入的是全长。各乘 0.5 得半轴距和半轮距，两者之和为旋转项系数。 */
  float turn = velocity->YawRadps * (0.5f * geometry->WheelbaseM + 0.5f * geometry->TrackWidthM);
  float r = geometry->WheelRadiusM;
  WheelSpeed_TypeDef result = {.Radps = {
    (x + y + turn) / r, (x - y - turn) / r, (x + y - turn) / r, (x - y + turn) / r
  }};
  for (unsigned i = 0; i < WHEEL_COUNT; ++i)
  {
    if (!isfinite(result.Radps[i])) return false;
  }
  *wheels = result;
  return true;
}

/**
  * @brief  正解，根据四轮实际转速估计车体速度，假设轮地接触无滑移。
  * @param  geometry 与逆解相同的几何参数。
  * @param  wheels 已换算到车轮轴且方向符合本模块约定的角速度。
  * @param  velocity 接收车体系速度。
  * @retval true 成功；false 参数无效或结果溢出，输出保留原值。
  */
bool MecanumWheel_Forward(const MecanumWheel_InitTypeDef *geometry,
                  const WheelSpeed_TypeDef *wheels, ChassisVelocity_TypeDef *velocity)
{
  if (!ValidGeometry(geometry) || wheels == NULL || velocity == NULL)
  {
    return false;
  }
  /* 轮速(rad/s) × 半径(m) 得到轮缘速度(m/s)。0.25 = 1/4，用于对四轮的带符号贡献取平均。 */
  float scale = 0.25f * geometry->WheelRadiusM;
  float fr = wheels->Radps[WHEEL_FRONT_RIGHT] * scale;
  float fl = wheels->Radps[WHEEL_FRONT_LEFT] * scale;
  float rl = wheels->Radps[WHEEL_REAR_LEFT] * scale;
  float rr = wheels->Radps[WHEEL_REAR_RIGHT] * scale;
  /* 由旋转项反求角速度时，除以同一个几何系数（半轴距 + 半轮距）。 */
  ChassisVelocity_TypeDef result = {
    .ForwardMps = fr + fl + rl + rr,
    .LeftMps = fr - fl + rl - rr,
    .YawRadps = (fr - fl - rl + rr) / (0.5f * geometry->WheelbaseM + 0.5f * geometry->TrackWidthM)
  };
  if (!isfinite(result.ForwardMps) || !isfinite(result.LeftMps) || !isfinite(result.YawRadps))
  {
    return false;
  }
  *velocity = result;
  return true;
}
