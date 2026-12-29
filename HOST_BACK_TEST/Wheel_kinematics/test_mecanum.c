/** @file test_mecanum.c @brief 常态四轮解算、安装方向与输入边界回归。 */
#include "HeavyWheel.h"
#include "../Host_Trace/HostTrace.h"
#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>

/**
 * @brief 用独立给定的轮轴符号与转子方向，逐轮核对基本运动的理论输出。
 */
static void CheckBasis(ChassisVelocity_TypeDef input, const int wheelSigns[WHEEL_COUNT])
{
  /* 选择给定使每轮速度幅值为 1 rad/s，整组结果能与独立手算对照。 */
  const int motorSigns[] = {-1, 1, 1, -1};
  WheelSpeed_TypeDef wheels;
  float rotor[WHEEL_COUNT];
  HOST_ASSERT(MecanumWheel_Inverse(&HeavyWheel_Geometry, &input, &wheels));
  HOST_ASSERT(HeavyWheel_InverseRPM(&input, rotor));
  for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
    HOST_ASSERT(fabsf(wheels.Radps[i] - wheelSigns[i]) < 1e-5f);
    HOST_ASSERT(fabsf(rotor[i] - wheelSigns[i] * motorSigns[i] * 183.38f) < 0.02f);
  }
}

/**
 * @brief 依次验证三种基本运动的方向、混合速度的往返精度和错误输入保留输出。
 */
int main(void)
{
  HOST_STEP("前进");
  CheckBasis((ChassisVelocity_TypeDef){0.075f,0,0}, (int[]){1,1,1,1});
  HOST_STEP("左移");
  CheckBasis((ChassisVelocity_TypeDef){0,0.075f,0}, (int[]){1,-1,1,-1});
  HOST_STEP("旋转");
  CheckBasis((ChassisVelocity_TypeDef){0,0,0.15625f}, (int[]){1,-1,-1,1});
  HOST_STEP("零速");
  CheckBasis((ChassisVelocity_TypeDef){0,0,0}, (int[]){0,0,0,0});

  HOST_STEP("混合运动正逆解往返");
  ChassisVelocity_TypeDef input = {.ForwardMps=-0.23f, .LeftMps=0.12f, .YawRadps=-0.15f};
  ChassisVelocity_TypeDef measured;
  float targets[WHEEL_COUNT];
  int16_t feedback[WHEEL_COUNT];
  WheelSpeed_TypeDef wheels;
  HOST_ASSERT(MecanumWheel_Inverse(&HeavyWheel_Geometry, &input, &wheels));
  HOST_ASSERT(MecanumWheel_Forward(&HeavyWheel_Geometry, &wheels, &measured));
  HOST_ASSERT(fabsf(input.ForwardMps-measured.ForwardMps)<1e-5f);
  HOST_ASSERT(fabsf(input.LeftMps-measured.LeftMps)<1e-5f);
  HOST_ASSERT(fabsf(input.YawRadps-measured.YawRadps)<1e-5f);
  HOST_ASSERT(HeavyWheel_InverseRPM(&input, targets));
  for (unsigned i=0; i<WHEEL_COUNT; ++i) feedback[i]=(int16_t)lroundf(targets[i]);
  HOST_ASSERT(HeavyWheel_ForwardRPM(feedback,&measured));
  /* 模拟 C620 整数 rpm 反馈：取整误差最多半个 rpm，正解允许对应的速度误差。 */
  HOST_ASSERT(fabsf(measured.ForwardMps-input.ForwardMps)<0.00021f);
  HOST_ASSERT(fabsf(measured.LeftMps-input.LeftMps)<0.00021f);
  HOST_ASSERT(fabsf(measured.YawRadps-input.YawRadps)<0.00043f);

  HOST_STEP("无效输入不覆盖旧结果");
  const float invalid[] = {NAN, INFINITY, FLT_MAX, FLT_MAX / 100.0f};
  for (unsigned j=0; j<sizeof invalid/sizeof invalid[0]; ++j) {
    float keep[] = {1,2,3,4};
    input.ForwardMps=invalid[j];
    HOST_ASSERT(!HeavyWheel_InverseRPM(&input,keep));
    for (unsigned i=0; i<WHEEL_COUNT; ++i) HOST_ASSERT(keep[i]==(float)(i+1));
  }
  MecanumWheel_InitTypeDef invalidGeometry=HeavyWheel_Geometry;
  invalidGeometry.WheelRadiusM=0;
  measured=(ChassisVelocity_TypeDef){1,2,3};
  HOST_ASSERT(!MecanumWheel_Forward(&invalidGeometry,&wheels,&measured));
  HOST_ASSERT(!HeavyWheel_InverseRPM(NULL,targets));
  HOST_ASSERT(!HeavyWheel_ForwardRPM(NULL,&measured));
  HOST_ASSERT(measured.ForwardMps==1 && measured.LeftMps==2 && measured.YawRadps==3);
  puts("ok heavy mecanum kinematics");
  return 0;
}
