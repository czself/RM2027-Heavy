#ifndef YZ_PROFILE_H
#define YZ_PROFILE_H
#include "yz_chassis.h"

bool yz_board_profile(YzConfig *cfg);
/* 输入适配器在收到新指令时调用，可在中断中提交。stamp_ms 使用采样时刻。
 * 仅保留最新请求，未取走的停车/急停请求优先。 */
bool yz_board_submit(const YzCommand *cmd);
bool yz_board_input(YzCommand *cmd);
#endif
