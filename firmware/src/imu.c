#include "imu.h"

#include "config.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"

#define DEG2RAD 0.017453292519943295f
#define G 9.80665f

typedef enum { F_NONE, F_MPU, F_ICM20948, F_ICM426, F_BMI160, F_LSM6, F_UNSUPPORTED } family_t;

static family_t fam = F_NONE;
static uint8_t addr = 0;
static const char *name = "none";
static float gscale = 0, ascale = 0;  // raw -> rad/s, raw -> m/s^2

static bool rd(uint8_t a, uint8_t reg, uint8_t *buf, size_t n) {
    if (i2c_write_timeout_us(I2C_PORT, a, &reg, 1, true, 5000) != 1) return false;
    return i2c_read_timeout_us(I2C_PORT, a, buf, n, false, 5000 + n * 40) == (int)n;
}

static bool wr(uint8_t a, uint8_t reg, uint8_t v) {
    uint8_t b[2] = {reg, v};
    return i2c_write_timeout_us(I2C_PORT, a, b, 2, false, 5000) == 2;
}

static const char *mpu_name(uint8_t who) {
    switch (who) {
        case 0x68: return "MPU-6050";
        case 0x70: return "MPU-6500";
        case 0x71: return "MPU-9250";
        case 0x73: return "MPU-9255";
        case 0x74: return "MPU-6515";
        case 0x19: return "MPU-6886";
        case 0x11: return "ICM-20600";
        case 0x12: return "ICM-20602";
        case 0xAF: return "ICM-20608";
        case 0x98: return "ICM-20689";
        default: return 0;
    }
}

static const char *lsm_name(uint8_t who) {
    switch (who) {
        case 0x69: return "LSM6DS3";
        case 0x6A: return "LSM6DSL/DS3TR-C";
        case 0x6B: return "LSM6DSR";
        case 0x6C: return "LSM6DSO/DSOX";
        case 0x6D: return "LSM6DSO32";
        default: return 0;
    }
}

static bool probe(void) {
    uint8_t w;
    for (uint8_t a = 0x68; a <= 0x69; a++) {
        if (rd(a, 0x75, &w, 1)) {
            const char *n = mpu_name(w);
            if (n) { fam = F_MPU; addr = a; name = n; return true; }
            if (w == 0x47) { fam = F_ICM426; addr = a; name = "ICM-42688-P"; return true; }
        }
        if (rd(a, 0x00, &w, 1)) {
            if (w == 0xEA) { fam = F_ICM20948; addr = a; name = "ICM-20948"; return true; }
            if (w == 0xD1) { fam = F_BMI160; addr = a; name = "BMI160"; return true; }
            if (w == 0x24) { fam = F_UNSUPPORTED; addr = a; name = "BMI270 (needs driver)"; return true; }
        }
    }
    for (uint8_t a = 0x6A; a <= 0x6B; a++) {
        if (rd(a, 0x0F, &w, 1)) {
            const char *n = lsm_name(w);
            if (n) { fam = F_LSM6; addr = a; name = n; return true; }
        }
    }
    return false;
}

bool imu_detect(void) {
    fam = F_NONE; addr = 0; name = "none";
    if (!probe()) return false;
    bool ok = true;
    switch (fam) {
        case F_MPU:
            ok &= wr(addr, 0x6B, 0x01);  // wake, PLL clock
            sleep_ms(50);
            ok &= wr(addr, 0x1A, 0x03);  // DLPF ~44 Hz
            ok &= wr(addr, 0x1B, 0x18);  // +-2000 dps
            ok &= wr(addr, 0x1C, 0x10);  // +-8 g
            gscale = DEG2RAD / 16.4f; ascale = G / 4096.f;
            break;
        case F_ICM20948:
            ok &= wr(addr, 0x7F, 0x00);  // bank 0
            ok &= wr(addr, 0x06, 0x01);  // wake
            sleep_ms(30);
            ok &= wr(addr, 0x07, 0x00);  // accel + gyro on
            ok &= wr(addr, 0x7F, 0x20);  // bank 2
            ok &= wr(addr, 0x01, 0x07);  // gyro +-2000 dps, DLPF on
            ok &= wr(addr, 0x14, 0x05);  // accel +-8 g, DLPF on
            ok &= wr(addr, 0x7F, 0x00);
            gscale = DEG2RAD / 16.4f; ascale = G / 4096.f;
            break;
        case F_ICM426:
            ok &= wr(addr, 0x4E, 0x0F);  // gyro + accel low-noise mode (defaults: 2000 dps, 16 g)
            sleep_ms(50);
            gscale = DEG2RAD / 16.4f; ascale = G / 2048.f;
            break;
        case F_BMI160:
            ok &= wr(addr, 0x7E, 0x11);  // accel normal
            sleep_ms(10);
            ok &= wr(addr, 0x7E, 0x15);  // gyro normal
            sleep_ms(100);
            ok &= wr(addr, 0x43, 0x00);  // +-2000 dps
            ok &= wr(addr, 0x41, 0x08);  // +-8 g
            gscale = DEG2RAD / 16.4f; ascale = G / 4096.f;
            break;
        case F_LSM6:
            ok &= wr(addr, 0x12, 0x44);  // BDU, auto-increment
            ok &= wr(addr, 0x10, 0x4C);  // accel 104 Hz, +-8 g
            ok &= wr(addr, 0x11, 0x4C);  // gyro 104 Hz, +-2000 dps
            gscale = 0.070f * DEG2RAD; ascale = 0.000244f * G;
            break;
        default:
            break;
    }
    if (!ok) { fam = F_UNSUPPORTED; name = "init failed"; }
    return ok && fam != F_UNSUPPORTED;
}

bool imu_present(void) { return fam != F_NONE && fam != F_UNSUPPORTED; }
const char *imu_name(void) { return name; }
uint8_t imu_addr(void) { return addr; }

static int16_t be(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }
static int16_t le(const uint8_t *p) { return (int16_t)((p[1] << 8) | p[0]); }

bool imu_read(float g[3], float a[3]) {
    uint8_t b[14];
    int16_t gr[3], ar[3];
    switch (fam) {
        case F_MPU:  // accel xyz, temp, gyro xyz (big-endian)
            if (!rd(addr, 0x3B, b, 14)) return false;
            for (int i = 0; i < 3; i++) { ar[i] = be(b + 2 * i); gr[i] = be(b + 8 + 2 * i); }
            break;
        case F_ICM20948:
        case F_ICM426:  // accel xyz, gyro xyz (big-endian)
            if (!rd(addr, fam == F_ICM426 ? 0x1F : 0x2D, b, 12)) return false;
            for (int i = 0; i < 3; i++) { ar[i] = be(b + 2 * i); gr[i] = be(b + 6 + 2 * i); }
            break;
        case F_BMI160:
        case F_LSM6:  // gyro xyz, accel xyz (little-endian)
            if (!rd(addr, fam == F_BMI160 ? 0x0C : 0x22, b, 12)) return false;
            for (int i = 0; i < 3; i++) { gr[i] = le(b + 2 * i); ar[i] = le(b + 6 + 2 * i); }
            break;
        default:
            return false;
    }
    for (int i = 0; i < 3; i++) { g[i] = gr[i] * gscale; a[i] = ar[i] * ascale; }
    return true;
}
