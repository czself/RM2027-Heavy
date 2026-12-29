#pragma once
#include "FreeRTOS.h"
typedef void *xTaskHandle;
/** @brief 核对 task 为当前任务，返回模拟的剩余栈字数。 */
uint32_t uxTaskGetStackHighWaterMark(xTaskHandle task);
