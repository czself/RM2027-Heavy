#include "can.h"
#include "usart.h"
#include "board/yz_clock.h"
#include "app/yz_report.h"
#include "board/drive/yz_bmi088.h"
#include "board/drive/yz_io.h"
#include "FreeRTOSConfig.h"
#include "yz_hardware.h"
#include "yz_runtime.h"
#include <string.h>

_Static_assert(__NVIC_PRIO_BITS == configPRIO_BITS, "NVIC priority bits");
enum { CAN_IRQ = 5, RADIO_IRQ = 6, LOG_IRQ = 9 };
_Static_assert(CAN_IRQ >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY, "CAN calls FreeRTOS");

static void wheel_bus_init(void)
{
    MX_CAN1_Init();
    hcan1.Init.Mode = CAN_MODE_NORMAL;
    hcan1.Init.AutoRetransmission = ENABLE;
    hcan1.Init.AutoBusOff = ENABLE;
    /* bxCAN 16 位列表，标准数据帧 0x201..204。CAN2 不启动。 */
    CAN_FilterTypeDef f = {
        .FilterBank = 0, .SlaveStartFilterBank = 14,
        .FilterMode = CAN_FILTERMODE_IDLIST, .FilterScale = CAN_FILTERSCALE_16BIT,
        .FilterFIFOAssignment = CAN_FILTER_FIFO0, .FilterActivation = ENABLE,
        .FilterIdLow = 0x201u << 5, .FilterIdHigh = 0x202u << 5,
        .FilterMaskIdLow = 0x203u << 5, .FilterMaskIdHigh = 0x204u << 5
    };
    if (HAL_CAN_Init(&hcan1) != HAL_OK || HAL_CAN_ConfigFilter(&hcan1, &f) != HAL_OK)
        Error_Handler();
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, CAN_IRQ, 0);
}

bool yz_hw_listen(void)
{
    /* 调度器和接收队列就绪后启动。TXOK 只由 yz_io_poll 消费。 */
    return HAL_CAN_Start(&hcan1) == HAL_OK &&
        HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING |
                                     CAN_IT_RX_FIFO0_OVERRUN) == HAL_OK;
}

bool yz_hw_bus_off(void) { return __HAL_CAN_GET_FLAG(&hcan1, CAN_FLAG_BOF); }
uint32_t yz_hw_cycles(void) { return DWT->CYCCNT; }

bool yz_hw_log(const char *line, uint16_t size)
{
    static uint8_t tx[YZ_REPORT_BYTES];
    if (huart1.gState != HAL_UART_STATE_READY || !size || size > sizeof tx) return false;
    memcpy(tx, line, size);
    return HAL_UART_Transmit_IT(&huart1, tx, size) == HAL_OK;
}

int main(void)
{
    HAL_Init();
    yz_clock_init();
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
    yz_board_imu_init();
    MX_USART1_UART_Init();
    HAL_NVIC_SetPriority(USART1_IRQn, LOG_IRQ, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    wheel_bus_init();
    if (!yz_io_init()) Error_Handler();
    HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, RADIO_IRQ, 0);
    HAL_NVIC_SetPriority(USART3_IRQn, RADIO_IRQ, 0);
    yz_runtime_start(&hcan1, &hcan2);
    Error_Handler();
}
