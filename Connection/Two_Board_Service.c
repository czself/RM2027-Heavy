/**
  * @file    Two_Board_Service.c
  * @brief   CAN3 发送事务、接收队列与板间状态机的轮询服务。
  */
#include "Two_Board_Service.h"
#include "Mc02CanBus.h"
#include <string.h>

static Mc02CanTxRequest linkRequest;

static bool linkPending;

static uint8_t pendingSequence; /* 提交给驱动的协议序号，等本机 TX Event 成功后才写入历史。 */

static uint32_t pendingSinceUs; /* 本笔请求交给驱动时的微秒时标，用于服务层超时。 */

static uint32_t counters[5];


/** @brief 上电初始化服务状态，在三路 CAN 初始化完成后调用一次。 */
void TwoBoardService_Init(void)
{
  memset(&linkRequest, 0, sizeof linkRequest);

  linkPending = false;

  pendingSequence = 0U;

  pendingSinceUs = 0U;

  memset(counters, 0, sizeof counters);
}


/** @brief 先处理 TX 完成和接收状态，再推进超时并提交下一帧。 */
int TwoBoardService_Poll(Link *link, uint32_t nowUs)
{
  int newFrames = 0;

  Mc02Can_Poll();

  Mc02Can_TxPoll();

  /* 只有 TX Event 确认真正成功发送，才将序号记入回显历史。 */
  if (linkPending && !linkRequest.Pending)
  {
    linkPending = false;

    if ((linkRequest.Flags & FDCAN_TX_EVENT) != 0U)
    {
      counters[2]++;

      link_commit_tx(link, pendingSequence, nowUs);
    }
    else
    {
      counters[3]++;

      link_abort_tx(link);
    }

    pendingSequence = 0U;
  }

  if (linkPending && (uint32_t)(nowUs - pendingSinceUs) > LINK_PERIOD_US)
  {
    Mc02Can_Abort(&linkRequest);

    linkPending = false;

    counters[3]++;

    link_abort_tx(link);

    pendingSequence = 0U;
  }

  /* 收包使用驱动记录的真实到达时标，保留时标钳制和先收后超时的顺序。 */
  Mc02CanFrame frame;

  while (Mc02Can_TakeRxBus(MC02_CAN_BUS3, &frame))
  {
    if (frame.id == LINK_ID_B1_TO_B2 || frame.id == LINK_ID_B2_TO_B1)
    {
      uint32_t receivedUs = (uint32_t)frame.rx_us;

      if ((int32_t)(receivedUs - nowUs) > 0)
      {
        receivedUs = nowUs;
      }

      if (link_rx(link, frame.id, frame.data, frame.dlc, receivedUs, nowUs) == 1)
      {
        newFrames++;
      }
    }
    else
    {
      counters[4]++;
    }
  }

  link_tick(link, nowUs);

  uint16_t id;

  uint8_t data[8];

  if (!linkPending && link_poll_tx(link, nowUs, &id, data))
  {
    if (Mc02Can_SendRequest(MC02_CAN_BUS3, id, LINK_DLC, data, &linkRequest) == HAL_OK)
    {
      linkPending = true;

      pendingSequence = data[2];

      pendingSinceUs = nowUs;

      counters[0]++;
    }
    else
    {
      counters[1]++;

      link_abort_tx(link);
    }
  }

  Mc02Can_TxPoll();

  return newFrames;
}


/** @brief 提供板级任务诊断计数快照，输出至少容纳五项。 */
void TwoBoardService_ReadCounters(uint32_t out[5])
{
  if (out == NULL)
  {
    return;
  }

  for (unsigned i = 0U; i < 5U; ++i)
  {
    out[i] = counters[i];
  }
}
