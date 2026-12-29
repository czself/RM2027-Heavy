#pragma once
#include <stddef.h>
#include "FreeRTOSConfig.h"
typedef uint32_t TickType_t;
/** @brief 返回主机预设的堆历史最小剩余字节数。 */
size_t xPortGetMinimumEverFreeHeapSize(void);
