// Minimal MPU6050 driver over I2C (Wire).
// Reads raw accelerometer, temperature and gyro counts in one burst.
//
// Also accepts the MPU6500 (WHO_AM_I = 0x70), which many GY-521 boards carry
// instead of a genuine MPU6050. Its accel/gyro registers and scale factors are
// the same; only the temperature formula differs.
#pragma once

#include <cstdint>

struct MpuRaw {
    int16_t accel[3];   // x y z, raw counts (16384 per g at +-2 g)
    int16_t temp;       // raw counts
    int16_t gyro[3];    // x y z, raw counts (131 per deg/s at +-250 deg/s)
};

// Starts I2C, checks WHO_AM_I, wakes the sensor and sets the ranges.
// Returns false if the sensor does not answer.
bool mpu_begin(int sda_pin, int scl_pin);

// Reads the WHO_AM_I register: 0x68 for an MPU6050, 0x70 for an MPU6500,
// -1 if nothing answers.
// Call after mpu_begin(), even if it returned false.
int mpu_who_am_i();

// Converts a raw temperature reading to deg C, using the formula of the detected chip.
float mpu_temp_c(int16_t raw);

// Reads one sample. Returns false on an I2C error.
bool mpu_read(MpuRaw& out);
