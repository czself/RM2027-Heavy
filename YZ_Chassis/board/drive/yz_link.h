#ifndef YZ_FIELD_LINK_H
#define YZ_FIELD_LINK_H
#include "motion/yz_frames.h"
#include "motion/yz_field.h"

/* DWT 原始计数相减后才换成微秒，避免 CYCCNT 回绕时窗口错误。 */
enum { YZ_CLOCK_MHZ=168, YZ_BATCH_US=4000, YZ_OFF_SLOT_US=850 };
typedef enum { YZ_LINK_IDLE, YZ_LINK_NEXT, YZ_LINK_TX, YZ_LINK_RX } YzLinkPhase;
typedef struct {
    YzPreview plan;
    YzReceipt request;
    YzLinkPhase phase;
    uint8_t index, retries;
    bool rejected;
    uint32_t start, submitted, tx_done, longest_us;
} YzFieldLink;

bool yz_link_begin(YzFieldLink *link, const YzMotion *m, const YzFeedback *fb,
                   const YzPreview *plan, uint32_t counter);
bool yz_link_expired(const YzFieldLink *link, uint32_t now, uint32_t counter);
const YzFrame *yz_link_submit(YzFieldLink *link, uint32_t counter);
bool yz_link_tx_ok(YzFieldLink *link, uint32_t counter);
bool yz_link_arbitration(YzFieldLink *link, uint32_t flags, uint32_t counter);
YzReason yz_link_reply(YzFieldLink *link, const YzChassis *c, YzFeedback *fb,
                       const YzFrame *frame, uint32_t now, uint32_t counter);
void yz_link_progress_stop(YzFieldLink *link, uint32_t counter);
#endif
