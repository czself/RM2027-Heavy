/**
  * @file    WheelKinematics.h
  * @brief   车体系以底盘中心为原点，x 向前、y 向左、逆时针为正。
  */
#ifndef WHEEL_KINEMATICS_H
#define WHEEL_KINEMATICS_H                /*!< 防止重复包含 WheelKinematics.h。 */

typedef struct
{
  float ForwardMps;          /*!< 前进速度，m/s。 */
  float LeftMps;             /*!< 左移速度，m/s。 */
  float YawRadps;            /*!< 绕中心的角速度，rad/s。 */
} ChassisVelocity_TypeDef;

typedef enum
{
  WHEEL_FRONT_RIGHT,         /*!< 右前，对应当前底盘 ID1。 */
  WHEEL_FRONT_LEFT,          /*!< 左前，对应当前底盘 ID2。 */
  WHEEL_REAR_LEFT,           /*!< 左后，对应当前底盘 ID3。 */
  WHEEL_REAR_RIGHT,          /*!< 右后，对应当前底盘 ID4。 */
  WHEEL_COUNT                  /*!< 四轮数组长度，不对应实际轮位。 */
} WheelIndex_TypeDef;

typedef struct
{
  float Radps[WHEEL_COUNT];  /*!< 车轮输出轴角速度，单位 rad/s，按 WheelIndex_TypeDef 排列。 */
} WheelSpeed_TypeDef;

#endif
