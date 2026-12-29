#ifndef RC_DT7_H
#define RC_DT7_H                          /*!< 防止重复包含 DT7.h。 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define DT7_FRAME_BYTES 18U               /*!< DT7 接收机单帧数据长度（字节）。 */

typedef struct
{
  int16_t RightX, RightY, LeftX, LeftY; /*!< 原始摇杆值减 1024。 */
  int16_t Dial;                         /*!< 中心化拨轮。 */
  uint8_t SwitchRight, SwitchLeft;      /*!< 1 上，3 中，2 下。 */
  int16_t MouseX, MouseY, MouseZ;  /*!< 鼠标三个方向的相对变化量。 */
  uint8_t MouseLeft, MouseRight;  /*!< 鼠标按键状态，1 表示按下。 */
  uint16_t Keys;                        /*!< DBUS 键盘位图。 */
} DT7_StateTypeDef;

/**
 * @brief 任务切出一帧后调用，解析DT7 原始输入。
 * @param[in] data 本次调用有效的完整帧首地址。
 * @param[in] size 帧长，必须为 18 字节。
 * @param[out] state 解码成功后写入的快照，失败不改写。
 * @return true 表示格式有效。
 */
bool DT7_Decode(const uint8_t *data, size_t size, DT7_StateTypeDef *state);
#endif
