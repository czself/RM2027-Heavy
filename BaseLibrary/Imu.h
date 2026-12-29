/** @file Imu.h @brief BMI088 身份与温度采集接口。 */
#ifndef RM2027_IMU_H
#define RM2027_IMU_H /*!< IMU 基础库头文件保护。 */

#include <stdbool.h>
#include <stdint.h>

#define IMU_SAMPLE_PERIOD_MS 1500U /*!< 测温及故障后重新探测间隔，ms。增大后，温度更新更慢。 */

/** @brief 平台传输与时钟接口。context 和回调在采集实例使用期间有效。 */
typedef struct
{
  void *context; /*!< 平台外设句柄，原样传给回调。 */
  bool (*transfer)(void *context, bool accel, uint8_t *tx, uint8_t *rx, uint16_t size);
                 /*!< 同步传输 size 字节。accel 选择加速度计，false 选择陀螺仪。回调负责片选，成功返回 true。 */
  uint32_t (*millis)(void *context); /*!< 读取单调毫秒时钟，允许 32 位回绕。 */
} Bmi088Bus;

typedef enum
{
  BMI088_PROBE,       /*!< 上电或故障后等待探测。 */
  BMI088_POWER_WAIT,  /*!< 已使能加速度计，等待第二次电源写入。 */
  BMI088_SAMPLING     /*!< 已进入活动模式，等待下一次测温。 */
} Bmi088Phase;

typedef enum
{
  BMI088_IDLE,        /*!< 轮询没有产生新报告。 */
  BMI088_READY,       /*!< 已写完电源配置，尚未取得新温度。 */
  BMI088_SAMPLE,      /*!< 本轮已通过身份、电源和温度范围检查。 */
  BMI088_SPI_ERROR,   /*!< SPI 传输失败。 */
  BMI088_ID_ERROR,    /*!< 任一器件身份不符。 */
  BMI088_POWER_ERROR, /*!< 电源回读不符。 */
  BMI088_RANGE_ERROR  /*!< 本轮取得了原始温度，但超出工作范围。 */
} Bmi088Event;

typedef struct
{
  Bmi088Bus bus;          /*!< 初始化时复制的总线与时钟接口。 */
  Bmi088Phase phase;      /*!< 由轮询更新的采集阶段。 */
  uint32_t lastMs;        /*!< 上次操作结束时的 HAL 毫秒时标。 */
  uint8_t accId;          /*!< 本次探测或采样读到的加速度计 ID，未读到时为 0。 */
  uint8_t gyroId;         /*!< 本次探测或采样读到的陀螺仪 ID，未读到时为 0。 */
  int32_t milliC;         /*!< 新温度，单位 0.001 ℃，仅 SAMPLE 和 RANGE_ERROR 事件可用。 */
} Bmi088;

/** @brief 使用平台回调建立采集实例，调用前确保片选已释放。
 * @param[out] sensor 非空实例，初始化后由轮询更新。
 * @param[in] bus 同步传输与毫秒时钟，两个回调均须有效，接口按值保存。
 */
void Bmi088_InitWithBus(Bmi088 *sensor, Bmi088Bus bus);

/** @brief 板级任务每轮检查时间，到期后推进一次电源配置或测温。
 * @param[in,out] sensor 已初始化的非空实例，失败后自动安排重试。
 * @return 本轮事件。IDLE 不代表新样本，失败时禁止沿用旧温度。
 */
Bmi088Event Bmi088_Poll(Bmi088 *sensor);

/** @brief 生成供正式与专项串口共用的故障原因。
 * @param[in] event 本轮采集事件。
 * @return 只读静态字符串，非故障事件返回 "none"。
 */
const char *Bmi088_Reason(Bmi088Event event);

#endif
