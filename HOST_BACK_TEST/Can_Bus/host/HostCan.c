/** @file HostCan.c @brief 电脑端模拟硬件接口，不替换 Mc02CanBus 的软件队列和收发逻辑。 */
#include "fdcan.h"
#include <string.h>

DWT_Type hostDwt;
CoreDebug_Type hostDebug;
uint32_t hostPrimask;


/** @brief 检查已绑定的端口及全局过滤参数，标准帧进入 FIFO0，扩展帧和远程帧被拒绝。 */
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t stdId,
                                             uint32_t extId, uint32_t stdRemote, uint32_t extRemote)
{
  return h->Instance && stdId == FDCAN_ACCEPT_IN_RX_FIFO0 && extId == FDCAN_REJECT &&
         stdRemote == FDCAN_REJECT_REMOTE && extRemote == FDCAN_REJECT_REMOTE ? HAL_OK : HAL_ERROR;
}


/** @brief 启动模拟控制器，记录状态供后续通知配置检查。 */
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h)
{
  if (((HostCanPort *)h)->failStart) return HAL_ERROR;
  h->State = HAL_FDCAN_STATE_BUSY;
  return HAL_OK;
}


/** @brief 核对控制器已启动，接收和错误事件均开启，发送由主循环轮询。 */
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t events, uint32_t indexes)
{
  if (((HostCanPort *)h)->failNotify) return HAL_ERROR;
  const uint32_t expected = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                            FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ERROR_WARNING;
  if (h->State != HAL_FDCAN_STATE_BUSY || events != expected || indexes != 0U) return HAL_ERROR;
  h->Instance->IE |= events;
  return HAL_OK;
}


/** @brief 查询指定句柄的 FIFO0 待读帧数，其他 FIFO 始终为空。 */
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *h, uint32_t fifo)
{
  return fifo == FDCAN_RX_FIFO0 ? ((const HostCanPort *)h)->fill : 0U;
}


/** @brief 从模拟 FIFO0 取出帧头和 8 字节载荷，注入读失败时保留原帧供下一次中断读取。 */
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo,
                                        FDCAN_RxHeaderTypeDef *header, uint8_t *data)
{
  HostCanPort *port = (HostCanPort *)h;

  if (!HAL_FDCAN_GetRxFifoFillLevel(h, fifo) || port->failRead)
  {
    port->failRead = false;
    return HAL_ERROR;
  }

  const HostRxSlot *slot = &port->fifo[port->readIndex];
  *header = slot->header;
  memcpy(data, slot->data, sizeof slot->data);
  port->readIndex = (port->readIndex + 1U) % HOST_FIFO0_SIZE;
  port->fill--;
  return HAL_OK;
}


/** @brief 记录提交成功的帧头与载荷，等待测试单独提供发送结果。 */
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,
                                               const FDCAN_TxHeaderTypeDef *header, const uint8_t *data)
{
  HostCanPort *port = (HostCanPort *)h;
  if (port->failWrite) return HAL_ERROR;

  port->tx = *header;
  memcpy(port->txData, data, sizeof port->txData);
  return HAL_OK;
}


/** @brief 每个注入的发送事件只取一次，事件为空时返回 HAL_ERROR。 */
HAL_StatusTypeDef HAL_FDCAN_GetTxEvent(FDCAN_HandleTypeDef *h, FDCAN_TxEventFifoTypeDef *event)
{
  HostCanPort *port = (HostCanPort *)h;
  if (!port->eventReady) return HAL_ERROR;

  *event = port->event;
  port->eventReady = false;
  return HAL_OK;
}


/** @brief 只有覆盖当前 8 个发送槽位的中止申请才计数，最终结果仍由驱动轮询。 */
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *h, uint32_t mask)
{
  if (mask != 0xFFU) return HAL_ERROR;
  ((HostCanPort *)h)->aborts++;
  return HAL_OK;
}
