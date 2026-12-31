#include "imu.h"

#include <stdio.h>

#include "config.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "pico/stdlib.h"

#define DEG2RAD 0.017453292519943295f
#define G 9.80665f

typedef enum { F_NONE, F_MPU, F_ICM20948, F_ICM426, F_BMI160, F_LSM6, F_LSM6V, F_UNSUPPORTED } family_t;
typedef enum { BUS_SPI, BUS_BB, BUS_I2C } bus_t;  // BB = software I2C on the SPI wires

static family_t fam = F_NONE;
static bus_t bus = BUS_SPI;
static uint8_t addr = 0;  // I2C only
static const char *name = "none";
static char where[8] = "-";
static float gscale = 0, ascale = 0;  // raw -> rad/s, raw -> m/s^2

// ---- software I2C on the IMU's wires (module SCL = GP6, SDA = GP7), for boards strapped to I2C ----
#define BB_SCL IMU_SCK_PIN
#define BB_SDA IMU_MOSI_PIN
static void bb_lo(uint p) { gpio_set_dir(p, GPIO_OUT); gpio_put(p, 0); }
static void bb_hi(uint p) { gpio_set_dir(p, GPIO_IN); }  // released: pulled up
static void bb_wait(void) { sleep_us(4); }                // ~100 kHz
static void bb_start(void) { bb_hi(BB_SDA); bb_hi(BB_SCL); bb_wait(); bb_lo(BB_SDA); bb_wait(); bb_lo(BB_SCL); }
static void bb_stop(void) { bb_lo(BB_SDA); bb_wait(); bb_hi(BB_SCL); bb_wait(); bb_hi(BB_SDA); bb_wait(); }
static bool bb_write(uint8_t b) {
    for (int i = 7; i >= 0; i--) {
        if (b & (1 << i)) bb_hi(BB_SDA); else bb_lo(BB_SDA);
        bb_wait(); bb_hi(BB_SCL); bb_wait(); bb_lo(BB_SCL);
    }
    bb_hi(BB_SDA); bb_wait(); bb_hi(BB_SCL); bb_wait();
    bool ack = !gpio_get(BB_SDA);
    bb_lo(BB_SCL);
    return ack;
}
static uint8_t bb_read(bool last) {
    uint8_t b = 0;
    bb_hi(BB_SDA);
    for (int i = 0; i < 8; i++) {
        bb_wait(); bb_hi(BB_SCL); bb_wait();
        b = (b << 1) | gpio_get(BB_SDA);
        bb_lo(BB_SCL);
    }
    if (last) bb_hi(BB_SDA); else bb_lo(BB_SDA);
    bb_wait(); bb_hi(BB_SCL); bb_wait(); bb_lo(BB_SCL); bb_hi(BB_SDA);
    return b;
}
static void bb_setup(void) {
    gpio_init(BB_SCL); gpio_init(BB_SDA);
    gpio_pull_up(BB_SCL); gpio_pull_up(BB_SDA);
    gpio_put(BB_SCL, 0); gpio_put(BB_SDA, 0);
    bb_hi(BB_SCL); bb_hi(BB_SDA);
    gpio_init(IMU_CS_PIN); gpio_set_dir(IMU_CS_PIN, GPIO_OUT); gpio_put(IMU_CS_PIN, 1);      // CS high = I2C mode
    gpio_init(IMU_MISO_PIN); gpio_set_dir(IMU_MISO_PIN, GPIO_OUT); gpio_put(IMU_MISO_PIN, 0); // SA0 low
    sleep_ms(2);
    bb_stop();
}

// ---- transport: same register API over SPI (bit 7 = read), software I2C or I2C0 ----
static bool rd(uint8_t reg, uint8_t *buf, size_t n) {
    if (bus == BUS_SPI) {
        uint8_t a = reg | 0x80;
        gpio_put(IMU_CS_PIN, 0);
        spi_write_blocking(IMU_SPI, &a, 1);
        spi_read_blocking(IMU_SPI, 0x00, buf, n);
        gpio_put(IMU_CS_PIN, 1);
        return true;
    }
    if (bus == BUS_BB) {
        bb_start();
        bool ok = bb_write(addr << 1) && bb_write(reg);
        if (ok) {
            bb_start();
            ok = bb_write((addr << 1) | 1);
            for (size_t i = 0; ok && i < n; i++) buf[i] = bb_read(i == n - 1);
        }
        bb_stop();
        return ok;
    }
    if (i2c_write_timeout_us(I2C_PORT, addr, &reg, 1, true, 5000) != 1) return false;
    return i2c_read_timeout_us(I2C_PORT, addr, buf, n, false, 5000 + n * 40) == (int)n;
}

static bool wr(uint8_t reg, uint8_t v) {
    bool ok = true;
    uint8_t b[2] = {reg & 0x7F, v};
    if (bus == BUS_SPI) {
        gpio_put(IMU_CS_PIN, 0);
        spi_write_blocking(IMU_SPI, b, 2);
        gpio_put(IMU_CS_PIN, 1);
    } else if (bus == BUS_BB) {
        bb_start();
        ok = bb_write(addr << 1) && bb_write(reg) && bb_write(v);
        bb_stop();
    } else {
        b[0] = reg;
        ok = i2c_write_timeout_us(I2C_PORT, addr, b, 2, false, 5000) == 2;
    }
    sleep_us(500);  // BMI160 in suspend mode needs >= 450 us between writes; harmless elsewhere
    return ok;
}

static void spi_setup(int mode) {
    spi_init(IMU_SPI, IMU_SPI_HZ);
    spi_set_format(IMU_SPI, 8, mode == 3 ? SPI_CPOL_1 : SPI_CPOL_0, mode == 3 ? SPI_CPHA_1 : SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(IMU_SCK_PIN, GPIO_FUNC_SPI);
    gpio_set_function(IMU_MOSI_PIN, GPIO_FUNC_SPI);
    gpio_set_function(IMU_MISO_PIN, GPIO_FUNC_SPI);
    gpio_pull_up(IMU_MISO_PIN);  // nothing answering reads 0xFF, which matches no chip ID
    gpio_init(IMU_CS_PIN);
    gpio_set_dir(IMU_CS_PIN, GPIO_OUT);
    gpio_put(IMU_CS_PIN, 1);
    sleep_ms(2);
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

// Reads the ID registers of each family on the current bus / address.
static bool identify(void) {
    uint8_t w;
    if (rd(0x75, &w, 1)) {
        const char *n = mpu_name(w);
        if (n) { fam = F_MPU; name = n; return true; }
        if (w == 0x47) { fam = F_ICM426; name = "ICM-42688-P"; return true; }
    }
    if (rd(0x00, &w, 1)) {
        if (w == 0xEA) { fam = F_ICM20948; name = "ICM-20948"; return true; }
        if (w == 0xD1) { fam = F_BMI160; name = "BMI160"; return true; }
        if (w == 0x24) { fam = F_UNSUPPORTED; name = "BMI270 (needs driver)"; return true; }
    }
    if (rd(0x0F, &w, 1)) {
        const char *n = lsm_name(w);
        if (n) { fam = F_LSM6; name = n; return true; }
        if (w == 0x70) { fam = F_LSM6V; name = "LSM6DSV16X"; return true; }  // newer register map
    }
    return false;
}

// Raw ID bytes, printed so a wiring fault can be told apart: all ff = MISO/SDO not driven
// (not connected, chip unpowered or CS not reaching it); all 00 = MISO stuck low.
static void print_ids(const char *how) {
    uint8_t r75 = 0, r00 = 0, r0f = 0;
    bool ok = rd(0x75, &r75, 1) & rd(0x00, &r00, 1) & rd(0x0F, &r0f, 1);
    if (ok) printf("I imu_probe %s reg75=%02x reg00=%02x reg0f=%02x\n", how, r75, r00, r0f);
    else printf("I imu_probe %s no ack\n", how);
}

static bool probe(void) {
    uint8_t dummy;
    static const int modes[2] = {3, 0};
    for (int m = 0; m < 2; m++) {
        bus = BUS_SPI;
        spi_setup(modes[m]);
        rd(0x7F, &dummy, 1);  // BMI160 switches from I2C to SPI mode on the first CS edge
        sleep_ms(1);
        if (identify()) { snprintf(where, sizeof where, "spi0"); return true; }
        print_ids(modes[m] == 3 ? "spi0 mode3" : "spi0 mode0");
    }
    spi_deinit(IMU_SPI);
    bus = BUS_BB;
    bb_setup();
    static const uint8_t bb_addrs[] = {0x68, 0x69, 0x6A, 0x6B};
    for (unsigned i = 0; i < sizeof bb_addrs; i++) {
        addr = bb_addrs[i];
        if (identify()) { snprintf(where, sizeof where, "sw%02x", addr); return true; }
        char how[32];
        snprintf(how, sizeof how, "swi2c(GP6=SCL,GP7=SDA) 0x%02x", addr);
        print_ids(how);
    }
    bus = BUS_I2C;
    static const uint8_t addrs[] = {0x68, 0x69, 0x6A, 0x6B};
    for (unsigned i = 0; i < sizeof addrs; i++) {
        addr = addrs[i];
        if (identify()) { snprintf(where, sizeof where, "0x%02x", addr); return true; }
    }
    return false;
}

bool imu_detect(void) {
    fam = F_NONE; name = "none"; snprintf(where, sizeof where, "-");
    if (!probe()) return false;
    bool spi = bus == BUS_SPI, ok = true;
    switch (fam) {
        case F_MPU:
            ok &= wr(0x6B, 0x01);                // wake, PLL clock
            sleep_ms(50);
            if (spi) ok &= wr(0x6A, 0x10);       // USER_CTRL: I2C interface off
            ok &= wr(0x1A, 0x03);                // DLPF ~44 Hz (1 kHz internal)
            ok &= wr(0x19, 9);                   // 1 kHz / (1 + 9) = 100 Hz
            ok &= wr(0x1B, 0x18);                // +-2000 dps
            ok &= wr(0x1C, 0x10);                // +-8 g
            ok &= wr(0x37, 0x00);                // INT: active high, push-pull, 50 us pulse
            ok &= wr(0x38, 0x01);                // INT on data ready
            gscale = DEG2RAD / 16.4f; ascale = G / 4096.f;
            break;
        case F_ICM20948:
            ok &= wr(0x7F, 0x00);                // bank 0
            ok &= wr(0x06, 0x01);                // wake
            sleep_ms(30);
            if (spi) ok &= wr(0x03, 0x10);       // USER_CTRL: I2C interface off
            ok &= wr(0x07, 0x00);                // accel + gyro on
            ok &= wr(0x0F, 0x00);                // INT1: active high, push-pull, pulse
            ok &= wr(0x11, 0x01);                // INT on raw data ready
            ok &= wr(0x7F, 0x20);                // bank 2
            ok &= wr(0x00, 10);                  // gyro 1.1 kHz / 11 = 100 Hz
            ok &= wr(0x01, 0x07);                // gyro +-2000 dps, DLPF on
            ok &= wr(0x14, 0x05);                // accel +-8 g, DLPF on
            ok &= wr(0x7F, 0x00);
            gscale = DEG2RAD / 16.4f; ascale = G / 4096.f;
            break;
        case F_ICM426:
            ok &= wr(0x4F, 0x08);                // gyro +-2000 dps, 100 Hz
            ok &= wr(0x50, 0x08);                // accel +-16 g, 100 Hz
            ok &= wr(0x14, 0x03);                // INT1: pulsed, push-pull, active high
            ok &= wr(0x64, 0x00);                // INT_CONFIG1: clear INT_ASYNC_RESET (datasheet)
            ok &= wr(0x65, 0x08);                // data ready -> INT1
            ok &= wr(0x4E, 0x0F);                // gyro + accel low-noise mode
            sleep_ms(50);
            gscale = DEG2RAD / 16.4f; ascale = G / 2048.f;
            break;
        case F_BMI160:
            ok &= wr(0x7E, 0x11);                // accel normal (default ODR 100 Hz)
            sleep_ms(10);
            ok &= wr(0x7E, 0x15);                // gyro normal (default ODR 100 Hz)
            sleep_ms(100);
            ok &= wr(0x43, 0x00);                // +-2000 dps
            ok &= wr(0x41, 0x08);                // +-8 g
            ok &= wr(0x53, 0x0A);                // INT1 output on, push-pull, active high
            ok &= wr(0x56, 0x80);                // data ready -> INT1
            ok &= wr(0x51, 0x10);                // data-ready interrupt on
            gscale = DEG2RAD / 16.4f; ascale = G / 4096.f;
            break;
        case F_LSM6:
            ok &= wr(0x12, 0x44);                // BDU, auto-increment
            ok &= wr(0x10, 0x4C);                // accel 104 Hz, +-8 g
            ok &= wr(0x11, 0x4C);                // gyro 104 Hz, +-2000 dps
            ok &= wr(0x0B, 0x80);                // data-ready as pulses
            ok &= wr(0x0D, 0x02);                // gyro data ready -> INT1
            gscale = 0.070f * DEG2RAD; ascale = 0.000244f * G;
            break;
        case F_LSM6V:  // LSM6DSV16X: CTRL1..CTRL8 at 0x10..0x17
            ok &= wr(0x12, 0x44);                // CTRL3: BDU, auto-increment
            ok &= wr(0x15, 0x04);                // CTRL6: gyro +-2000 dps
            ok &= wr(0x17, 0x02);                // CTRL8: accel +-8 g
            ok &= wr(0x13, 0x02);                // CTRL4: data-ready as pulses
            ok &= wr(0x0D, 0x02);                // INT1_CTRL: gyro data ready -> INT1
            ok &= wr(0x10, 0x06);                // CTRL1: accel 120 Hz, high-performance
            ok &= wr(0x11, 0x06);                // CTRL2: gyro 120 Hz, high-performance
            sleep_ms(20);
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
const char *imu_where(void) { return where; }

static int16_t be(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }
static int16_t le(const uint8_t *p) { return (int16_t)((p[1] << 8) | p[0]); }

bool imu_read(float g[3], float a[3]) {
    uint8_t b[14];
    int16_t gr[3], ar[3];
    switch (fam) {
        case F_MPU:  // accel xyz, temp, gyro xyz (big-endian)
            if (!rd(0x3B, b, 14)) return false;
            for (int i = 0; i < 3; i++) { ar[i] = be(b + 2 * i); gr[i] = be(b + 8 + 2 * i); }
            break;
        case F_ICM20948:
        case F_ICM426:  // accel xyz, gyro xyz (big-endian)
            if (!rd(fam == F_ICM426 ? 0x1F : 0x2D, b, 12)) return false;
            for (int i = 0; i < 3; i++) { ar[i] = be(b + 2 * i); gr[i] = be(b + 6 + 2 * i); }
            break;
        case F_BMI160:
        case F_LSM6:
        case F_LSM6V:  // gyro xyz, accel xyz (little-endian)
            if (!rd(fam == F_BMI160 ? 0x0C : 0x22, b, 12)) return false;
            for (int i = 0; i < 3; i++) { gr[i] = le(b + 2 * i); ar[i] = le(b + 6 + 2 * i); }
            break;
        default:
            return false;
    }
    for (int i = 0; i < 3; i++) { g[i] = gr[i] * gscale; a[i] = ar[i] * ascale; }
    return true;
}
