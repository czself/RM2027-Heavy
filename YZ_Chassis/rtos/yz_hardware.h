#ifndef YZ_HARDWARE_H
#define YZ_HARDWARE_H

#include <stdint.h>
#include <stdbool.h>

/* 任务侧的三个硬件操作与耗时测量。控制算法和任务均不直接访问寄存器。 */
bool yz_hw_listen(void);
bool yz_hw_bus_off(void);
bool yz_hw_log(const char *line, uint16_t size);
uint32_t yz_hw_cycles(void);
#endif
