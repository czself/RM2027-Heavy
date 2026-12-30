/** @file LegAssist.h @brief USART1 上下箭头驱动的双后腿与履带辅助接口。 */
#ifndef RM2027_LEG_ASSIST_H
#define RM2027_LEG_ASSIST_H /*!< 双后腿辅助接口头文件保护。 */

#include <stdbool.h>
#include <stdint.h>

/** @brief 当前腿与履带状态快照，供板1速度遥测只读使用。 */
typedef struct
{
  uint8_t coreState; /*!< 双腿状态机枚举值，见 LegAssistCore.h。 */
  uint8_t fault; /*!< 双腿锁存故障枚举值，0 表示无故障。 */
  uint8_t legFreshMask; /*!< bit0/1 表示左右后腿反馈在 60 ms 内有效。 */
  uint8_t legStatus[2]; /*!< 左右后腿达妙反馈状态码。 */
  int16_t legX_mrad[2]; /*!< 左右后腿伸腿坐标，mrad。 */
  int16_t legTorque_cNm[2]; /*!< 左右后腿当前力矩给定，0.01 N·m。 */
  uint8_t trackFreshMask; /*!< bit0/1 表示左右履带反馈在 60 ms 内有效。 */
  uint8_t trackStatus[2]; /*!< 左右履带达妙反馈状态码。 */
} LegAssistDiagnostics;

/** @brief 初始化板1 CAN2 双后腿状态机，不使能电机。
 * @return 无返回值。电机只在有效抬腿命令到达且反馈预检通过后使能。
 */
void LegAssist_Init(void);

/** @brief 更新抬腿保持状态并推进 CAN2 后腿与履带控制。由底盘任务每轮调用。
 * @param[in] raiseHeld USART1 面板当前要求保持抬腿时为 true。
 * @param[in] leftTrackTargetRadps 左履带目标转速，rad/s，含前后与差速符号。
 * @param[in] rightTrackTargetRadps 右履带目标转速，rad/s，含前后与差速符号。
 * @param[in] nowUs 与 Mc02Can_TimeUs64 同源的低 32 位微秒时标。
 */
void LegAssist_Poll(bool raiseHeld, float leftTrackTargetRadps,
                    float rightTrackTargetRadps, uint32_t nowUs);

/** @brief 复制后腿状态机、位置/力矩与履带状态的只读遥测快照。
 * @param[in] nowUs 与 Mc02Can_TimeUs64 同源的低 32 位微秒时标。
 * @param[out] diagnostics 输出结构体，调用成功时完整覆盖；不可为 NULL。
 */
void LegAssist_GetDiagnostics(uint32_t nowUs, LegAssistDiagnostics *diagnostics);


/** @brief 查询后腿序列是否仍在运行；麦轮继续执行现有底盘方向命令。
 * @return 后腿预检、使能、抬腿、保持、回落、失能或故障状态时为 true。
 */
bool LegAssist_IsBusy(void);

/** @brief 取消抬腿保持并请求后腿受控收回，串口失联和底盘停机路径调用。
 * @param[in] nowUs 与 Mc02Can_TimeUs64 同源的低 32 位微秒时标。
 */
void LegAssist_Release(uint32_t nowUs);

/** @brief 急停后锁止两腿并请求失能，不自动执行收腿。
 * @param[in] nowUs 与 Mc02Can_TimeUs64 同源的低 32 位微秒时标。
 */
void LegAssist_EStop(uint32_t nowUs);

#endif
