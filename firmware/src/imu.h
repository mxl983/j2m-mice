#pragma once
#include <stdbool.h>
#include <stdint.h>

// Probes I2C0 for a common 6-axis IMU (MPU-6050/6500/9250 family, ICM-20948, ICM-42688,
// BMI160, LSM6DS3/DSL/DSO family) and configures gyro +-2000 dps, accel +-8 g (or +-16 g).
bool imu_detect(void);
bool imu_present(void);
const char *imu_name(void);
uint8_t imu_addr(void);
// gyro in rad/s, accel in m/s^2, sensor axes as printed on the chip.
bool imu_read(float gyro[3], float accel[3]);
