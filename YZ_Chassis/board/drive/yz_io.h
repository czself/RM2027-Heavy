#ifndef YZ_IO_H
#define YZ_IO_H
#include "motion/yz_frames.h"

bool yz_io_init(void);
void yz_io_read(YzRadio *rc);
/* 每次提交邮箱前都检查最新接收状态，故障时撤销本批尚未发出的命令。 */
YzReason yz_io_poll(bool allow_new_tx, const YzMotion *m, const YzFeedback *fb);
bool yz_io_busy(void);
bool yz_io_queue(const YzPreview *batch);
void yz_io_feedback(const YzFrame *frame);
void yz_io_cancel(void);
#endif
