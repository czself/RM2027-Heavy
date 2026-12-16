/* 主机上的寄存器应答桩。测试不会调用 OpenOCD，也不连接实物。 */
#include "dm_probe.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "%d: %s\n", __LINE__, #expr); exit(1); } } while (0)
volatile DmReport report;
static unsigned motors[2][16], wrote, saved, polled;
static bool corrupt, ignore, no_ack, wrong_id, target_appears, no_store_ack, stale;
static const DmRequest req = { 2, 1, 5, 0x31, 27, 1, 1u << 1 };

void delay_ms(uint32_t ms) { CHECK(ms == 10 || ms >= 30); }

bool exchange(uint32_t bus, uint32_t lo, uint32_t hi, DmReply *r)
{
    unsigned op = (lo >> 16) & 255, id = lo & 65535, reg = lo >> 24;
    CHECK(bus && bus <= 2 && id && id <= 15);
    *r = (DmReply){req.master, lo, 0, 8};
    if (op == DM_READ) {
        polled++;
        CHECK(!hi);
        if (!motors[bus-1][id]) return false;
        if (corrupt) r->lo ^= 1;
        switch (reg) {
            case DM_ESC: r->hi = wrong_id ? id + 1 : id; break;
            case DM_MASTER: r->hi = req.master; break;
            case DM_MODE: r->hi = req.mode; break;
            case DM_VERSION: r->hi = req.version + (saved && stale); break;
            case DM_P: case DM_V: case DM_T: r->hi = 0x41480000; break;
            default: CHECK(false);
        }
        return true;
    }
    CHECK(bus == req.bus);
    if (op == DM_WRITE) {
        CHECK(reg == DM_ESC && hi == req.new_id && id == req.old_id && ++wrote == 1);
        if (!ignore) {
            motors[1][id] = target_appears;
            motors[1][hi] = 1;
        }
        r->hi = hi;
        return !no_ack;
    }
    CHECK(op == DM_SAVE && reg == 1 && !hi && id == req.new_id && wrote == 1 && ++saved == 1);
    r->len = 4;
    return !no_store_ack;
}

static void init(void)
{
    report = (DmReport){0};
    memset(motors, 0, sizeof motors);
    motors[1][1] = 1;
    wrote = saved = polled = 0;
    corrupt = ignore = no_ack = wrong_id = target_appears = no_store_ack = stale = false;
}

static void check(unsigned expected, unsigned writes, unsigned stores)
{
    scan();
    CHECK(report.result == SCANNED && !wrote && !saved && polled >= 30);
    change(&req);
    CHECK(report.result == expected && wrote == writes && saved == stores);
    change(&req);
    CHECK(report.result == INVALID && wrote == writes && saved == stores);
}

int main(void)
{
    init(); check(CHANGED, 1, 1);
    CHECK(report.ack_write && report.ack_save);
    init(); motors[1][1] = 0; check(AMBIGUOUS, 0, 0);
    init(); motors[0][1] = 1; check(AMBIGUOUS, 0, 0);
    init(); motors[1][5] = 1; check(AMBIGUOUS, 0, 0);
    init(); corrupt = true; check(AMBIGUOUS, 0, 0);
    init(); wrong_id = true; check(AMBIGUOUS, 0, 0);
    init(); report.tx_fail[1] = 1; check(AMBIGUOUS, 0, 0);
    init(); report.errors = 1; check(AMBIGUOUS, 0, 0);
    init(); ignore = true; check(WRITE_FAILED, 1, 0);
    init(); no_ack = true; check(CHANGED, 1, 1);
    CHECK(!report.ack_write && report.ack_save);
    init(); target_appears = true; check(TEMPORARY, 1, 0);
    init(); stale = true; check(VERIFY_FAILED, 1, 1);
    init(); no_store_ack = true; check(STORE_UNCONFIRMED, 1, 1);
    init(); scan(); motors[1][5] = 1;
    change(&req);
    CHECK(report.result == CHECK_FAILED && !wrote && !saved);
    init(); scan();
    DmRequest same = req;
    same.new_id = 1;
    change(&same);
    CHECK(report.result == MATCHED && !wrote && !saved);
    init(); scan();
    same.new_id = 16;
    change(&same);
    CHECK(report.result == INVALID && !wrote && !saved);
    init(); motors[1][2] = 1; scan();
    DmRequest distinct = req;
    distinct.expected_mask |= 1u << 2;
    change(&distinct);
    CHECK(report.result == CHANGED && wrote == 1 && saved == 1 && motors[1][2]);
    init(); scan();
    change(&distinct);
    CHECK(report.result == AMBIGUOUS && !wrote && !saved);
    puts("DM scan and single-write checks passed");
    return 0;
}
