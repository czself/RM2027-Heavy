/** @file Bmi088.h @brief MC02 板载 BMI088 的双器件身份、电源回读和测温接口。 */
#ifndef BMI088_H
#define BMI088_H  /*!< 防止重复包含 BMI088 采集接口。 */

#include "spi.h"
#include "Imu.h"

/** @brief 板级启动时释放片选并准备首次探测，不在初始化过程中等待传感器。
 * @param[out] sensor 非空采集实例，保留至任务结束。
 * @param[in,out] spi 已初始化且在运行期间有效的 SPI2 句柄。
 */
void Bmi088_Init(Bmi088 *sensor, SPI_HandleTypeDef *spi);

#endif
