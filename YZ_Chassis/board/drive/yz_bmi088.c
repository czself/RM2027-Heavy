#include "yz_bmi088.h"
#if YZ_CHASSIS_IMU
/* Bosch BMI088，ACC SPI 读多一个空字节。每组均重新检查两个 ID。 */
enum { ACC_ID = 0x1e, GYR_ID = 0x0f };
static bool read1(const YzBmiBus *b, bool gyro, uint8_t reg, uint8_t *value)
{
    uint8_t packet[3] = {0x80u | reg, 0, 0};
    if (!b->transfer(gyro, packet, gyro ? 2 : 3)) return false;
    *value = packet[gyro ? 1 : 2];
    return true;
}

static bool write1(const YzBmiBus *b, bool gyro, uint8_t reg, uint8_t data)
{
    uint8_t packet[2] = {reg, data};
    return b->transfer(gyro, packet, 2);
}

static bool ids(const YzBmiBus *b)
{
    uint8_t id;
    /* 上电和软复位后先用一次 CS 上升沿切到 SPI，舍弃首读。 */
    if (!read1(b, false, 0, &id)) return false;
    b->delay_ms(2);
    return read1(b, false, 0, &id) && id == ACC_ID && read1(b, true, 0, &id) && id == GYR_ID;
}

YzBmiResult yz_bmi_init(const YzBmiBus *b)
{
    if (!b || !b->transfer || !b->delay_ms) return YZ_BMI_NONE;
    b->delay_ms(50);
    if (!ids(b)) return YZ_BMI_NO_ID;
    if (!write1(b, false, 0x7e, 0xb6) || !write1(b, true, 0x14, 0xb6)) return YZ_BMI_RESET;
    b->delay_ms(80);
    if (!ids(b)) return YZ_BMI_RESET;
    /* 加速度 ±6g，400 Hz。陀螺 ±500 °/s，400 Hz、47 Hz 带宽。
     * INT3 高有效推挽，连接 PC5。只检查有效位，带宽寄存器 bit7 只读。 */
    static const struct { bool gyro; uint8_t reg, value, mask; } init[] = {
        {false, 0x7d, 0x04, 0x04}, {false, 0x7c, 0x00, 0x03},
        {false, 0x40, 0xaa, 0xff}, {false, 0x41, 0x01, 0x03},
        {true,  0x0f, 0x02, 0x07}, {true,  0x10, 0x03, 0x07},
        {true,  0x16, 0x01, 0x03}, {true,  0x18, 0x01, 0x81},
        {true,  0x15, 0x80, 0xc0}
    };
    for (unsigned i = 0; i < sizeof init / sizeof *init; ++i) {
        uint8_t value;
        if (!write1(b, init[i].gyro, init[i].reg, init[i].value)) return YZ_BMI_CONFIG;
        b->delay_ms(3);
        if (!read1(b, init[i].gyro, init[i].reg, &value) ||
            (value & init[i].mask) != init[i].value) return YZ_BMI_CONFIG;
    }
    b->delay_ms(10);
    return YZ_BMI_OK;
}

static float raw(const uint8_t *p, float step)
{
    const int v = p[0] | (p[1] << 8);
    return (v < 32768 ? v : v - 65536) * step;
}

static YzVec3 xyz(const uint8_t *p, float step)
{
    return (YzVec3){raw(p, step), raw(p+2, step), raw(p+4, step)};
}

YzBmiResult yz_bmi_read(const YzBmiBus *b, bool new_edge, uint32_t now, YzImuSample *out)
{
    if (!b || !b->transfer || !out) return YZ_BMI_NONE;
    if (!new_edge) return YZ_BMI_NO_EDGE;
    uint8_t acc_status[6] = {0x80}, gyro[9] = {0x80}, accel[8] = {0x92};
    if (!b->transfer(false, acc_status, sizeof acc_status) ||
        !b->transfer(true, gyro, sizeof gyro)) return YZ_BMI_IO;
    if (acc_status[2] != ACC_ID || (acc_status[4] & 0x1d) || !(acc_status[5] & 0x80) ||
        gyro[1] != GYR_ID) return YZ_BMI_STATUS;
    if (!b->transfer(false, accel, sizeof accel)) return YZ_BMI_IO;
    *out = (YzImuSample){
        .accel_g = xyz(accel + 2, 6.0f / 32768),
        .gyro_radps = xyz(gyro + 3, (500.0f / 32768) * (3.14159265f / 180)),
        .stamp_ms = now
    };
    return YZ_BMI_OK;
}
#endif
