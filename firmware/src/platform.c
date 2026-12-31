#include "platform.h"

#include "config.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"

#define CHUNK 512  // bytes of payload per I2C write (the firmware upload writes 32 KB at once)

static uint32_t timeout_us(uint32_t bytes) { return 20000u + bytes * 25u; }

uint8_t RdMulti(VL53L5CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size) {
    uint8_t a = p->address >> 1;
    uint8_t r[2] = {reg >> 8, reg & 0xff};
    if (i2c_write_timeout_us(I2C_PORT, a, r, 2, true, timeout_us(2)) != 2) return 1;
    if (i2c_read_timeout_us(I2C_PORT, a, values, size, false, timeout_us(size)) != (int)size) return 1;
    return 0;
}

uint8_t WrMulti(VL53L5CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size) {
    static uint8_t buf[CHUNK + 2];
    uint8_t a = p->address >> 1;
    uint32_t off = 0;
    while (off < size) {  // the sensor auto-increments, so chunks go to reg + offset
        uint32_t n = size - off > CHUNK ? CHUNK : size - off;
        uint16_t r = reg + off;
        buf[0] = r >> 8;
        buf[1] = r & 0xff;
        memcpy(buf + 2, values + off, n);
        if (i2c_write_timeout_us(I2C_PORT, a, buf, n + 2, false, timeout_us(n + 2)) != (int)(n + 2)) return 1;
        off += n;
    }
    return 0;
}

uint8_t RdByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t *value) { return RdMulti(p, reg, value, 1); }

uint8_t WrByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t value) { return WrMulti(p, reg, &value, 1); }

uint8_t Reset_Sensor(VL53L5CX_Platform *p) {
    (void)p;  // not used by the ULD; tof.c power-cycles via LPN itself
    return 0;
}

void SwapBuffer(uint8_t *buffer, uint16_t size) {
    for (uint32_t i = 0; i + 3 < size; i += 4) {
        uint32_t t = ((uint32_t)buffer[i] << 24) | ((uint32_t)buffer[i + 1] << 16) | ((uint32_t)buffer[i + 2] << 8) |
                     buffer[i + 3];
        memcpy(&buffer[i], &t, 4);
    }
}

uint8_t WaitMs(VL53L5CX_Platform *p, uint32_t ms) {
    (void)p;
    sleep_ms(ms);
    return 0;
}
