#ifndef YZ_FIELD_H
#define YZ_FIELD_H
#include "yz_motion.h"

enum { YZ_REG_ROUNDS = 8, YZ_STILL_ROUNDS = 16, YZ_ALL_DM = 15, YZ_BOTH_LEGS = 12 };
#define YZ_FIELD_HOME_TOL_RAD .005f

bool yz_field_valid(const YzMotion *m);
YzBatch yz_field_batch(const YzMotion *m);
uint8_t yz_field_rid(unsigned index);
bool yz_field_register(const YzConfig *cfg, uint8_t id, uint8_t rid, uint32_t value);
void yz_field_stop(YzMotion *m, bool complete);
bool yz_field_guard(YzMotion *m, const YzRadio *r, YzFeedback *fb, uint32_t delta);
YzReason yz_field_check_stroke(YzMotion *m, const float q[2]);
YzReason yz_pair_tick(YzMotion *m, const YzRadio *r, const YzFeedback *fb,
                      const float q[2], uint32_t delta, YzCommand *cmd);
bool yz_field_confirm(YzMotion *m, const YzRadio *r, bool steady);
bool yz_field_unloaded(const YzMotion *m, const YzFeedback *fb);
bool yz_field_load(const YzMotion *m, const YzFeedback *fb);
bool yz_field_settled(const YzFeedback *fb);
void yz_field_freeze(YzMotion *m, const float q[2], YzCommand *cmd);
bool yz_field_support(const YzMotion *m, const float q[2], const YzFeedback *fb, YzCommand *cmd);
#endif
