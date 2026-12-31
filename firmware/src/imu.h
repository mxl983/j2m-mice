#pragma once
#include <stdbool.h>
#include <stdint.h>

// Probes SPI0 first (the IMU's wiring), then I2C0, for a common 6-axis IMU: MPU-6500/9250 family,
// ICM-20948, ICM-42688-P, BMI160, LSM6DS3/DSL/DSO family, LSM6DSV16X. Configures gyro +-2000 dps, accel
// +-8 g (ICM-42688: +-16 g), ~100 Hz output and a data-ready pulse on INT1.
bool imu_detect(void);
bool imu_present(void);
const char *imu_name(void);
const char *imu_where(void);  // "spi0", "0x68", ... or "-"
// gyro in rad/s, accel in m/s^2, sensor axes as printed on the chip.
bool imu_read(float gyro[3], float accel[3]);
