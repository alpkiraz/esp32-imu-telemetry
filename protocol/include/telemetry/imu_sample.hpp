// One raw MPU6050 reading and its 16-byte payload encoding.
//
// Payload layout (little-endian):
//   offset 0   uint32  t_us      microseconds since boot
//   offset 4   int16   accel[3]  raw counts, x y z
//   offset 10  int16   gyro[3]   raw counts, x y z
//
// Raw counts are sent, not physical units: the sensor's own integers are exact,
// and the PC applies the scale factors.
#pragma once

#include <cstddef>
#include <cstdint>

namespace telemetry {

constexpr std::uint8_t MSG_IMU = 0x01;
constexpr std::size_t IMU_PAYLOAD_SIZE = 16;

struct ImuSample {
    std::uint32_t t_us = 0;
    std::int16_t accel[3] = {0, 0, 0};
    std::int16_t gyro[3] = {0, 0, 0};
};

// Writes IMU_PAYLOAD_SIZE bytes into `out` and returns IMU_PAYLOAD_SIZE.
std::size_t pack_imu(const ImuSample& s, std::uint8_t* out);

// Reads a payload back. Returns false if `len` is not IMU_PAYLOAD_SIZE.
bool unpack_imu(const std::uint8_t* payload, std::size_t len, ImuSample& out);

}  // namespace telemetry
