#pragma once
#include "stm32h7xx_hal.h"
typedef unsigned SPI_HandleTypeDef;
typedef unsigned GPIO_TypeDef;
extern SPI_HandleTypeDef hspi2;
extern GPIO_TypeDef hostPort;
#define ACC_CS_GPIO_Port (&hostPort) /*!< 测试用片选端口。 */
#define GYRO_CS_GPIO_Port (&hostPort) /*!< 与加速度计共用模拟端口。 */
#define ACC_CS_Pin 1U /*!< 加速度计片选位。 */
#define GYRO_CS_Pin 8U /*!< 陀螺仪片选位。 */
enum {GPIO_PIN_SET = 1, GPIO_PIN_RESET = 0};
/** @brief 测试桩记录 port 上 pin 的片选电平 level。 */
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, unsigned level);
/** @brief 模拟 spi 交换 size 字节，tx 为输入，rx 为输出，timeout 单位 ms，返回 HAL 状态。 */
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *spi, uint8_t *tx, uint8_t *rx,
                                          uint16_t size, uint32_t timeout);
/** @brief 返回模拟时钟的毫秒数。 */
uint32_t HAL_GetTick(void);
