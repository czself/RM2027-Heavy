#include "report.h"
#include "yz_plant.h"
#include "field_samples.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x)) {                                                                                \
            fprintf(stderr, "%d %d time %u stage %u reason %u cycles %u line %d %s\n", test,       \
                    offset, t, b.stage, b.reason, b.cycles, __LINE__, #x);                         \
            exit(1);                                                                               \
        }                                                                                          \
    } while (0)
static Report report = {.id = LOG_ID};

static void run(int test, int offset)
{
    Bench b;
    unsigned t = 0, seen[4] = {0}, corrected = 0;
    CHECK(bench_init(&b));
    float v[4] = {0};
    for (t = 0; t < 14500; ++t) {
        unsigned now = t + offset;
        int seq = (int)t - 2000;
        int which = seq < 0 ? -1 : seq / 2400;
        int dur = seq < 0 ? 0 : seq % 2400;
        for (int i = 0; i < 4; ++i) {
            Wheel *w = &b.w[i];
            w->temp = 22;
            v[i] += .003f * (b.amps[i] - v[i] * (b.amps[i] ? 1.4f : 6.5f));
            if (test == 16 && i == 2) v[i] = 0;
            unsigned q = w->angle + (int)(v[i] * .13653f);
            if (test == 15 && t == 2300 && i == 3) q += 4096;
            bench_sample(&b, i, now, q & 8191, (int)v[i]);
        }
        if (t >= 2300) {
            if (test == 1) b.w[1].stamp = now - 10;
            if (test == 2) b.w[0].rpm = 635;
            if (test == 3) b.w[3].rpm = 150;
            if (test == 4) b.faults = 1;
            if (test == 5) b.w[2].current = 1800;
            if (test == 6) b.w[0].temp = 95;
            if (test == 7) b.w[1].travel = b.base[1];
        }
        if (t % 14 == 0 && !(test == 8 && t >= 2300)) {
            YzPilot p = {.sa = t >= 1070 && t < 12000, .sb = YZ_DOWN, .sc = YZ_DOWN};
            if (which >= 0 && which < 4 && dur < ((test == 13) ? 1800 : 1100))
                p.ch[which > 1 ? 0 : 2] = which % 2 ? -660 : 660;
            if (t >= 2300 && test == 9) p.flags = 12;
            if (t >= 2300 && test == 10) p.sa = false;
            if (t >= 2300 && test == 11) p.sb = YZ_UP;
            uint8_t raw[25];
            yz_sbus(&p, raw);
            if (t >= 1000 && t < 1070) memcpy(raw, sa_mid, 25);
            yz_radio_feed(&b.radio, raw, 25, now);
        }
        bench_step(&b, now, t == 800 && test != 12);
        if (!test) {
            Record sample;
            if (trial_record(&b, now, &sample)) {
                CHECK(report.length < RECORDS);
                report.data[report.length++] = sample;
            }
        }
        for (int i = 0; i < 4; ++i) {
            int cmd = b.amps[i];
            const YzAxis *axis = b.core.wheel_axis + i;
            if (b.stage == RUN && axis->active && axis->nominal != axis->request)
                corrected |= 1u << i;
            CHECK(abs(cmd) <= CAP);
            if (!cmd) continue;
            CHECK(b.stage == RUN && b.radio.valid && b.radio.enabled);
            CHECK(which >= 0 && which < 4 && dur < 1550 && b.direction == which + 1);
            int expect = (int[][4]){
                {-1, 1, 1, -1}, {1, -1, -1, 1}, {-1, -1, -1, -1}, {1, 1, 1, 1}}[which][i];
            CHECK(expect * cmd > 0);
            seen[which] |= 1u << i;
        }
        if (test == 12) CHECK(!b.cycles);
        if (test == 15 && t >= 2300) CHECK(b.stage >= ZERO && (b.faults & 2048));
        if (test == 16 && t >= 2400) CHECK(b.stage >= ZERO && b.reason == ANGLE &&
                                            b.core.angle_fault_id == 3);
        if (test > 0 && test < 12 && t >= 2800) CHECK(b.stage >= ZERO);
    }
    if (test > 0 && test < 12) {
        static const enum Reason expected[] = {
            OK, FEEDBACK, OVER_SPEED, WRONG_WAY, BUS, CURRENT, FEEDBACK, NO_RESPONSE,
            NO_RC, LINK, LINK, LINK
        };
        CHECK(b.stage == LOCK && b.reason == (unsigned)expected[test]);
    } else if (!test || test == 13) {
        CHECK(b.cycles == 4 && b.stage == LOCK);
#ifdef YZ_TRIAL_CASCADE
        CHECK(corrected == 15);
#else
        CHECK(!corrected);
#endif
        for (int i = 0; i < 4; ++i)
            CHECK(seen[i] == 15);
    }
}

/* 现场第一轮落地时四次前推用掉了四个动作。复现这一顺序，并在锁停后
 * 再推右杆和重复请求，检查上一段命令不会恢复。电机反馈由本测试合成。 */
static void floor_sequence(int offset)
{
    const int test = 14;
    const unsigned order[] = {1, 1, 1, 1, 2, 3, 4, 4};
    unsigned t = 0, seen = 0;
    Bench b;
    CHECK(bench_init(&b));
    for (t = 0; t < 11000; ++t) {
        uint32_t now = t + offset;
        unsigned n = t < 1600 ? 0 : (t - 1600) / 1200;
        unsigned dir = order[n];
        for (unsigned i = 0; i < 4; ++i) {
            Wheel *w = &b.w[i];
            w->temp = 20;
            const int rpm = b.amps[i] / 4;
            bench_sample(&b, i, now, (w->angle + rpm / 8) & 8191, rpm);
        }
        if (t % 14 == 0) {
            YzPilot p = {.sa = t >= 1000, .sb = YZ_DOWN, .sc = YZ_DOWN};
            if (t >= 1600 && (t - 1600) % 1200 < 460)
                p.ch[dir <= 2 ? 2 : 0] = dir % 2 ? 450 : -450;
            uint8_t raw[ET08_FRAME_BYTES];
            yz_sbus(&p, raw);
            CHECK(yz_radio_feed(&b.radio, raw, sizeof raw, now));
        }
        bench_step(&b, now, t == 800 || t >= 8800);
        CHECK(b.cycles <= 6);
        for (unsigned i = 0; i < 4; ++i) {
            if (!b.amps[i]) continue;
            CHECK(n < 6 && b.stage == RUN && b.cycles == n + 1 && b.direction == (int)dir);
            seen |= 1u << n;
        }
    }
    CHECK(seen == 63 && b.stage == LOCK && b.reason == NORMAL);
}

int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "--sample")) {
        run(0, -3000);
        return fwrite(&report, sizeof report, 1, stdout) != 1;
    }
    if (argc != 1) return 2;
    for (int x = -32768; x < 32768; ++x) {
        int y = -(int)(x / 2);
        uint32_t packed = pair(x, y);
        if (pair(y, x) != ((packed << 16) | (packed >> 16))) return 3;
        if (abs(x) > CAP) {
            if (packed) return 1;
            continue;
        }
        if ((int16_t)((packed >> 8 & 255) | (packed & 255) << 8) != x ||
            (int16_t)((packed >> 24) | ((packed >> 16) & 255) << 8) != y)
            return 2;
    }
    for (int i = 0; i <= 13; ++i) {
        report.length = 0;
        run(i, 0);
        report.length = 0;
        run(i, -3000);
    }
    floor_sequence(0);
    floor_sequence(-3000);
#ifdef YZ_TRIAL_CASCADE
    for (int i = 15; i <= 16; ++i) {
        run(i, 0);
        run(i, -3000);
    }
    puts("PASS: 34 cascade trials, all four angle corrections, discontinuity and stalled rotor");
#else
    puts("PASS: 30 trial cases, six-move limit, shutdown, guard faults, wrap-around, CAN pairing");
#endif
}
