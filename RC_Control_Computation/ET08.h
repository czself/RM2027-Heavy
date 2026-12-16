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
  int16_t RightX, RightY, LeftX, LeftY;
  int16_t KnobLeft, KnobRight;
  uint8_t SaSb, SdSc;                   /*!< 六档索引 0 至 5，未匹配为 0xFF。 */
  uint8_t Digital17, Digital18;
  uint8_t FrameLost, Failsafe;
} ET08_StateTypeDef;

bool ET08_Decode(const uint8_t *data, size_t size, ET08_StateTypeDef *state);
#endif
