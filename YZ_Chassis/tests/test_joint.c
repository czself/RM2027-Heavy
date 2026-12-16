#include "dm_probe.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%d %s\n", __LINE__, #x); exit(1); } } while (0)

int main(void)
{
    DmJoint j = {0};
    CHECK(sizeof(DmReport) == 378 * 4);
    for (unsigned i = 0; i < 8; ++i)
        CHECK(dm_account_tx(&j, TX_ARBITRATION, 0, i));
    CHECK(!dm_account_tx(&j, TX_ARBITRATION, 0, 8));
    CHECK(j.attempts == 9 && j.alst == 9 && j.peak_retry == 8);
    CHECK(!dm_account_tx(&j, TX_TIMEOUT, 0xa00053, 0));
    CHECK(!dm_account_tx(&j, TX_REJECTED, 0xa00053, 0));
    CHECK(!j.txerr && !j.last_terr_esr && j.other == 1 && j.timeout == 1);
    CHECK(!dm_account_tx(&j, TX_ERROR, 0xa00053, 0));
    CHECK(!dm_account_tx(&j, TX_OK, 0, 1));
    CHECK(j.attempts == 13 && j.txerr == 1 && j.last_terr_esr == 0xa00053 && j.alst == 9);

    dm_record_wheel(&j, 0x200, 8, 0, 0, 0);
    dm_record_wheel(&j, 0x209, 8, 0, 0, 0);
    dm_record_wheel(&j, 0x201, 7, 0, 0, 0);
    dm_record_wheel(&j, 0x202, 8, 0x20, 0, 0);
    CHECK(j.non_wheel == 2 && j.invalid == 2);
    for (unsigned i = 0; i < 8; ++i) {
        dm_record_wheel(&j, 0x201 + i, 8, 0x2efbff1f, 0, 45);
        CHECK(j.wheel[i].peak == 1234);
        dm_record_wheel(&j, 0x201 + i, 8, 0x00800000, 1, 1100);
        dm_record_wheel(&j, 0x201 + i, 8, 0x00010000, 2, 2050);
        const DmWheelRecord *w = &j.wheel[i];
        CHECK(w->count == 3 && w->first == 45 && w->last == 2050 && w->gap == 1055);
        CHECK(w->peak == 32768 && w->lo == 0x10000 && w->hi == 2);
    }
    puts("CAN1 joint counters and bounded arbitration retry passed");
    return 0;
}
