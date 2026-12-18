#ifndef YZ_IO_H
#define YZ_IO_H
#include "motion/yz_frames.h"

#if defined(YZ_DRIVE_BOARD) && !YZ_STANDALONE_WHEELS && !defined(YZ_INPUT_ONLY)
#define YZ_FIELD_BOARD 1
bool yz_io_bind_field(const YzMotion *m, YzFeedback *fb);
YzReason yz_io_dm_reply(const YzFrame *f, uint32_t now);
uint32_t yz_io_longest_us(void);
#endif

bool yz_io_init(void);
void yz_io_read(YzRadio *rc);
#if YZ_DAP_KEYBOARD
typedef struct { uint32_t magic, input, status; } YzDapMailbox;
extern volatile YzDapMailbox yz_dap;
void yz_io_report(const YzMotion *motion);
#endif
/* 每次提交邮箱前都检查最新接收状态，故障时撤销本批尚未发出的命令。 */
YzReason yz_io_poll(bool allow_new_tx, const YzMotion *m, const YzFeedback *fb);
bool yz_io_busy(void);
bool yz_io_queue(const YzPreview *batch);
void yz_io_feedback(const YzFrame *frame);
void yz_io_cancel(void);
#endif
