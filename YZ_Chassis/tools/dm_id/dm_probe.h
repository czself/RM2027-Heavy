#ifndef YZ_DM_PROBE_H
#define YZ_DM_PROBE_H
#include <stdbool.h>
#include <stdint.h>

/* ID 为 1..15 时，速度和位置速度模式的控制 ID 分别有偏移。
 * 这里完全不发送模式控制帧，只访问标准帧 0x7ff。 */
#ifndef DM_SCAN_BUS
#define DM_SCAN_BUS 0
#endif
#ifdef DM_JOINT
#if defined(DM_ALLOW_ID) || DM_SCAN_BUS != 1
#error "DM_JOINT only supports CAN1 read requests"
#endif
#include "dm_joint.h"
#endif
enum { DM_READ = 0x33, DM_WRITE = 0x55, DM_SAVE = 0xaa,
       DM_MASTER = 7, DM_ESC = 8, DM_MODE = 10, DM_VERSION = 14,
       DM_P = 21, DM_V = 22, DM_T = 23, DM_MAX = 15 };
#ifdef DM_POSE
#if !defined(DM_JOINT) || defined(DM_ALLOW_ID)
#error "Position capture requires the read-only CAN1 image"
#endif
enum { DM_TIMEOUT_RID = 9, DM_PM = 80, DM_XOUT = 81, DM_REFRESH = 0xcc, DM_ROUNDS = 16 };
typedef struct {
    uint32_t us, valid, pm, xout, lo, hi;
} DmPose;
static inline bool pose_query(uint32_t lo, uint32_t hi)
{
    unsigned id = lo & 65535u;
    return id >= 5 && id <= 8 && !hi &&
        (lo == (id | (DM_REFRESH << 16)) ||
         lo == (id | (DM_READ << 16) | (DM_TIMEOUT_RID << 24)) ||
         lo == (id | (DM_READ << 16) | (DM_PM << 24)) ||
         lo == (id | (DM_READ << 16) | (DM_XOUT << 24)));
}
#endif
typedef struct {
    uint32_t bus, id, master, version, mode, pmax, vmax, tmax, valid;
} DmFound;
typedef struct {
    uint32_t phase, result, total, errors, ack_write, ack_save;
    uint32_t sent[2], rx[2], tx_fail[2], esr[2];
    DmFound found[2 * DM_MAX];
    DmFound after;
    uint32_t loopback[2], passive[2], first_id[2], last_id[2], rx_edges[2];
    uint32_t tx_low[2], rx_low[2], samples[2];
    uint32_t adc_bat;
#ifdef DM_JOINT
    DmJoint joint;
#endif
#ifdef DM_POSE
    DmPose poses[DM_ROUNDS][4];
    uint32_t timeout_valid, timeout_raw[4], group_us[DM_ROUNDS];
#endif
} DmReport;
typedef struct {
    uint32_t src, lo, hi, len;
} DmReply;
typedef struct {
    uint32_t bus, old_id, new_id, master, version, mode, expected_mask;
} DmRequest;
enum {
    SCANNED = 1, CHANGED, MATCHED, NO_CLOCK, NO_CAN, INVALID, AMBIGUOUS,
    CHECK_FAILED, WRITE_FAILED, TEMPORARY, STORE_UNCONFIRMED, VERIFY_FAILED
};
extern volatile DmReport report;
bool exchange(uint32_t bus, uint32_t lo, uint32_t hi, DmReply *reply);
void delay_ms(uint32_t n);
void scan(void);
#ifdef DM_ALLOW_ID
void change(const DmRequest *req);
#endif
#endif
