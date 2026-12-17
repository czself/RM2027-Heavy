#include "can.h"
#include "usart.h"
#include "FreeRTOSConfig.h"
#include "yz_runtime.h"

extern DMA_HandleTypeDef hdma_usart3_rx;
volatile uint32_t yz_panic_code;

void yz_panic(uint32_t code)
{
    __disable_irq();
    yz_panic_code = code;
    /* 严重异常时撤销所有待发邮箱。失去控制器后仍依赖电调超时和独立断电。 */
    if (__HAL_RCC_CAN1_IS_CLK_ENABLED()) {
        CAN1->TSR = CAN_TSR_ABRQ0 | CAN_TSR_ABRQ1 | CAN_TSR_ABRQ2;
        CAN1->MCR |= CAN_MCR_INRQ | CAN_MCR_NART;
    }
    for (;;) __WFI();
}

void Error_Handler(void) { yz_panic(5); }
void NMI_Handler(void) { yz_panic(6); }
void HardFault_Handler(void) { yz_panic(7); }
void MemManage_Handler(void) { yz_panic(8); }
void BusFault_Handler(void) { yz_panic(9); }
void UsageFault_Handler(void) { yz_panic(10); }
void DebugMon_Handler(void) {}
void DMA1_Stream1_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_usart3_rx); }
void USART3_IRQHandler(void) { HAL_UART_IRQHandler(&huart3); }
void USART1_IRQHandler(void) { HAL_UART_IRQHandler(&huart1); }
void EXTI9_5_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_5); }
void CAN1_RX0_IRQHandler(void) { HAL_CAN_IRQHandler(&hcan1); }

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *can)
{
    if (can == &hcan1) yz_rx_error_from_isr();
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
    if (can != &hcan1) return;
    for (unsigned i = 0; i < 3 && HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0); ++i) {
        YzRxFrame item = {.received_ms = HAL_GetTick(), .frame = {.bus = 1}};
        CAN_RxHeaderTypeDef header;
        if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, item.frame.data) != HAL_OK) {
            yz_rx_error_from_isr();
            return;
        }
        if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA || header.DLC != 8 ||
            header.StdId < 0x201 || header.StdId > 0x204) continue;
        item.frame.id = (uint16_t)header.StdId;
        item.frame.dlc = 8;
        yz_rx_from_isr(&item);
    }
}
