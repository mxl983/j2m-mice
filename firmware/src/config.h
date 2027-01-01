// Pin map and settings. Matches the wiring spec in README.md ("Wiring").
#pragma once

#define FW_VERSION "j2m-fw 0.4.0"

// ---- I2C0: 6x VL53L5CX (+ IMU, if one is on the bus) ----
#define I2C_PORT        i2c0
#define I2C_SDA_PIN     8
#define I2C_SCL_PIN     9
#define I2C_FAST_HZ     1000000   // tried first; falls back to I2C_SLOW_HZ if a sensor fails
#define I2C_SLOW_HZ     400000

// LPN pins, index 0..5 = S1..S6
#define TOF_COUNT       6
static const unsigned TOF_LPN_PINS[TOF_COUNT] = {12, 11, 10, 13, 14, 15};
// New 7-bit address for S1..S6 (0x29 is the power-on default). Kept clear of IMU addresses.
#define TOF_ADDR_BASE   0x30
#define TOF_RESOLUTION  16        // 16 = 4x4 zones (what the policy was trained on), 64 = 8x8
#define TOF_FREQ_HZ     30
// Sensors in use at boot (bit 0 = S1). The Pi sends "E <mask>" from host/config.json tof_enabled.
#define TOF_ENABLE_DEFAULT 0x3F

// ---- IMU on SPI0 (module pins: SCL=SCK, SDA=MOSI, SDO/SA0=MISO, CS) ----
#define IMU_SPI         spi0
#define IMU_MISO_PIN    4         // module SDO / SA0
#define IMU_CS_PIN      5         // module CS
#define IMU_SCK_PIN     6         // module SCL
#define IMU_MOSI_PIN    7         // module SDA
#define IMU_INT1_PIN    2         // module INT1 (data ready); INT2 not connected
#define IMU_SPI_HZ      1000000   // MPU-family config registers need <= 1 MHz

// ---- TB6612FNG (STBY tied to 3V3) ----
#define MOT_PWMA_PIN    16
#define MOT_AIN1_PIN    17
#define MOT_AIN2_PIN    18
#define MOT_BIN1_PIN    19
#define MOT_BIN2_PIN    20
#define MOT_PWMB_PIN    21
#define MOT_PWM_HZ      20000
#define MOT_TIMEOUT_MS  400       // motors stop if no "M" command arrives for this long

// ---- Quadrature encoders ----
#define ENC1_A_PIN      26
#define ENC1_B_PIN      27
#define ENC2_A_PIN      3
#define ENC2_B_PIN      22

// ---- ADC ----
#define ADC_PIN         28
#define ADC_INPUT       2

// ---- Safety ----
#define WATCHDOG_MS     2000      // main loop stalled this long -> the Pico resets itself

// ---- Telemetry ----
#define STATUS_PERIOD_US 20000    // "S" line at 50 Hz
