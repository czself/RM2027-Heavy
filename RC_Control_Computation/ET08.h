#ifndef RC_ET08_H
#define RC_ET08_H                         /*!< 防止重复包含 ET08.h。 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ET08_FRAME_BYTES 25U              /*!< ET08 接收机单个 SBUS 数据帧的长度（字节）。 */
#define ET08_SWITCH_UNKNOWN 0xFFU         /*!< 拨杆通道值未匹配到有效档位时使用的标记。 */

typedef struct
{
  uint16_t Raw[16];                    /*!< CH1 至 CH16，范围 0 至 2047。 */
  int16_t RightX, RightY, LeftX, LeftY;  /*!< 摇杆原始量减 1024，通道顺序为右 X、右 Y、左 Y、左 X。 */
  int16_t KnobLeft, KnobRight;  /*!< CH7、CH8 原始量减 1024。 */
  uint8_t SaSb, SdSc;                   /*!< 六档索引 0 至 5，未匹配为 0xFF。 */
  uint8_t Digital17, Digital18;  /*!< 数字通道，取值 0 或 1。 */
  uint8_t FrameLost, Failsafe;  /*!< 接收机报告的丢帧位、失控位。 */
} ET08_StateTypeDef;

/**
 * @brief 任务切出一帧后调用，解析ET08 原始输入。
 * @param[in] data 本次调用有效的完整帧首地址。
 * @param[in] size 帧长，必须为 25 字节。
 * @param[out] state 解码成功后写入的快照，失败不改写。
 * @return true 表示格式有效。仍需检查丢帧和失控位。
 */
bool ET08_Decode(const uint8_t *data, size_t size, ET08_StateTypeDef *state);
#endif
