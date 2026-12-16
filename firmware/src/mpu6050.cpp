#include "mpu6050.h"

#include <Arduino.h>
#include <Wire.h>

namespace {

constexpr uint8_t MPU_ADDR = 0x68;
constexpr uint8_t ID_MPU6050 = 0x68;
constexpr uint8_t ID_MPU6500 = 0x70;

uint8_t chip_id = 0;   // set by mpu_begin()

// Register addresses, from the MPU-6000/6050 Register Map document.
constexpr uint8_t REG_CONFIG = 0x1A;         // digital low-pass filter
constexpr uint8_t REG_GYRO_CONFIG = 0x1B;    // gyro range
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;   // accel range
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;   // first of 14 data bytes
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;     // power and sleep
constexpr uint8_t REG_WHO_AM_I = 0x75;

bool write_reg(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool read_regs(uint8_t reg, uint8_t* buf, size_t n) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;   // repeated start, keep the bus
    if (Wire.requestFrom(MPU_ADDR, static_cast<uint8_t>(n)) != n) return false;
    for (size_t i = 0; i < n; ++i) buf[i] = Wire.read();
    return true;
}

// The MPU6050 sends the HIGH byte first (big-endian),
// the opposite of our telemetry frames (little-endian).
int16_t be16(const uint8_t* p) {
    return static_cast<int16_t>((p[0] << 8) | p[1]);   // BOŞLUK 1
}

}  // namespace

bool mpu_begin(int sda_pin, int scl_pin) {
    Wire.begin(sda_pin, scl_pin, 400000);   // 400 kHz "fast mode"

    uint8_t who = 0;
    if (!read_regs(REG_WHO_AM_I, &who, 1)) return false;
    if (who != ID_MPU6050 && who != ID_MPU6500) return false;
    chip_id = who;

    // The sensor powers up asleep. Writing 0 clears the SLEEP bit (bit 6).
    if (!write_reg(REG_PWR_MGMT_1, 0x00)) return false;   // BOŞLUK 2
    delay(100);

    write_reg(REG_ACCEL_CONFIG, 0x00);   // +-2 g
    write_reg(REG_GYRO_CONFIG, 0x00);    // +-250 deg/s
    write_reg(REG_CONFIG, 0x03);         // low-pass filter ~44 Hz
    return true;
}

int mpu_who_am_i() {
    uint8_t who = 0;
    return read_regs(REG_WHO_AM_I, &who, 1) ? who : -1;
}

float mpu_temp_c(int16_t raw) {
    // Formulas from each chip's register map.
    if (chip_id == ID_MPU6500) return raw / 333.87f + 21.0f;
    return raw / 340.0f + 36.53f;
}

bool mpu_read(MpuRaw& out) {
    // 14 bytes: AX AY AZ TEMP GX GY GZ, two bytes each, high byte first.
    uint8_t buf[14];
    if (!read_regs(REG_ACCEL_XOUT_H, buf, 14)) return false;   // BOŞLUK 3

    out.accel[0] = be16(buf + 0);
    out.accel[1] = be16(buf + 2);   // BOŞLUK 4
    out.accel[2] = be16(buf + 4);   // BOŞLUK 5
    out.temp = be16(buf + 6);
    out.gyro[0] = be16(buf + 8);    // BOŞLUK 6
    out.gyro[1] = be16(buf + 10);    // BOŞLUK 7
    out.gyro[2] = be16(buf + 12);    // BOŞLUK 8
    return true;
}
