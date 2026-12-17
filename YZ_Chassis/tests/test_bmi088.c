#include "board/drive/yz_bmi088.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)

/* SPI 寄存器模型，不依赖目标板。对字节数和空字节位置作独立检查。 */
static uint8_t reg[2][128];
static unsigned calls, fail_call, elapsed;
static bool reset_acc, config_fault;

static void delay(uint32_t ms) { elapsed += ms; }

static bool transfer(bool gyro, uint8_t *p, unsigned n)
{
    if (++calls == fail_call) return false;
    const unsigned addr = p[0] & 0x7f;
    if (!(p[0] & 0x80)) {
        CHECK(n == 2);
        if (!gyro && addr == 0x7e && p[1] == 0xb6) reset_acc = true;
        reg[gyro][addr] = p[1];
        if (gyro && addr == 0x10) reg[1][addr] |= 0x80;
        if (config_fault && addr == 0x41) reg[0][addr] = 3;
        return true;
    }
    const unsigned pad = gyro ? 1 : 2;
    CHECK(n > pad && addr+n-pad <= 128);
    memset(p, 0xab, pad);
    if (!gyro && reset_acc) {
        reset_acc = false;
        memset(p+pad, 0xff, n-pad);
    } else {
        memcpy(p+pad, reg[gyro]+addr, n-pad);
    }
    return true;
}

int main(void)
{
    const YzBmiBus bus = {transfer, delay};
    CHECK(yz_bmi_init(NULL) == YZ_BMI_NONE);
    CHECK(yz_bmi_init(&bus) == YZ_BMI_NO_ID);
    reg[0][0] = 0x1e;
    reg[1][0] = 0x0f;
    config_fault = true;
    CHECK(yz_bmi_init(&bus) == YZ_BMI_CONFIG);
    config_fault = false;
    reset_acc = true;
    elapsed = 0;
    CHECK(yz_bmi_init(&bus) == YZ_BMI_OK && elapsed >= 130);
    CHECK(reg[0][0x7d] == 4 && reg[0][0x7c] == 0 && reg[0][0x41] == 1);
    CHECK(reg[1][0x0f] == 2 && reg[1][0x10] == 0x83 && reg[1][0x15] == 0x80);
    CHECK(reg[1][0x16] == 1 && reg[1][0x18] == 1);
    reg[0][3] = 0x80;
    memcpy(reg[0]+0x12, (uint8_t[]){0x00,0x10,0x00,0xf0,0x55,0x15}, 6);
    memcpy(reg[1]+2, (uint8_t[]){0x00,0x40,0x00,0xc0,0,0x80}, 6);
    YzImuSample s = {0};
    CHECK(yz_bmi_read(&bus, false, 11, &s) == YZ_BMI_NO_EDGE);
    CHECK(yz_bmi_read(&bus, true, 12, &s) == YZ_BMI_OK && s.stamp_ms == 12);
    CHECK(s.accel_g.x == .75f && s.accel_g.y == -.75f && fabsf(s.accel_g.z - 1) < .0001f);
    CHECK(fabsf(s.gyro_radps.x - 4.363323f) < .0001f);
    CHECK(fabsf(s.gyro_radps.y + 4.363323f) < .0001f);
    CHECK(fabsf(s.gyro_radps.z + 8.726646f) < .0001f);
    for (unsigned at = 1; at <= 3; ++at) {
        fail_call = calls + at;
        CHECK(yz_bmi_read(&bus, true, 20, &s) == YZ_BMI_IO && s.stamp_ms == 12);
    }
    reg[1][0] = 0xff;
    CHECK(yz_bmi_read(&bus, true, 24, &s) == YZ_BMI_STATUS);
    reg[1][0] = 0x0f;
    reg[0][3] = 0;
    CHECK(yz_bmi_read(&bus, true, 28, &s) == YZ_BMI_STATUS);
    reg[0][3] = 0x80;
    reg[0][2] = 1;
    CHECK(yz_bmi_read(&bus, true, 32, &s) == YZ_BMI_STATUS && s.stamp_ms == 12);
    puts("PASS BMI088 initialization, register checks, CS dummy byte, scales, DRDY and I/O loss");
}
