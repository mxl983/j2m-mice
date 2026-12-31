// VL53L5CX ULD platform layer for the Pico 2 (replaces ST's template platform.h).
#pragma once

#include <stdint.h>
#include <string.h>

typedef struct {
    uint16_t address;  // 8-bit form, as the ULD uses it (default 0x52 = 7-bit 0x29)
} VL53L5CX_Platform;

#define VL53L5CX_NB_TARGET_PER_ZONE 1U

// Only read what we use: fewer bytes per frame on the shared I2C bus.
#define VL53L5CX_DISABLE_AMBIENT_PER_SPAD
#define VL53L5CX_DISABLE_NB_SPADS_ENABLED
#define VL53L5CX_DISABLE_SIGNAL_PER_SPAD
#define VL53L5CX_DISABLE_RANGE_SIGMA_MM
#define VL53L5CX_DISABLE_REFLECTANCE_PERCENT
#define VL53L5CX_DISABLE_MOTION_INDICATOR

uint8_t RdByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t *value);
uint8_t WrByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t value);
uint8_t RdMulti(VL53L5CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size);
uint8_t WrMulti(VL53L5CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size);
uint8_t Reset_Sensor(VL53L5CX_Platform *p);
void SwapBuffer(uint8_t *buffer, uint16_t size);
uint8_t WaitMs(VL53L5CX_Platform *p, uint32_t ms);
