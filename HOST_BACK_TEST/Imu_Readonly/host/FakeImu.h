#pragma once
#include "spi.h"
extern uint8_t accRegs[128], gyroRegs[128]; /*!< 模拟加速度计和陀螺仪寄存器。 */
extern unsigned selected, fail; /*!< 当前片选和传输失败注入开关。 */
extern uint32_t tick; /*!< 测试用 HAL 毫秒时钟。 */
extern char line[200]; /*!< 最近一行串口文本。 */
