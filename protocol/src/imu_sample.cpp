#include "telemetry/imu_sample.hpp"

namespace telemetry {

namespace {

// Shifts and masks give little-endian bytes on any CPU, unlike memcpy,
// which copies whatever byte order the CPU happens to use.
void put_u16(std::uint8_t* p, std::uint16_t v) {
    p[0] = static_cast<std::uint8_t>(v & 0xFF);
    p[1] = static_cast<std::uint8_t>(v >> 8);
}

void put_u32(std::uint8_t* p, std::uint32_t v) {
    for (int i = 0; i < 4; ++i) p[i] = static_cast<std::uint8_t>(v >> (8 * i));
}

std::uint16_t get_u16(const std::uint8_t* p) {
    return static_cast<std::uint16_t>(p[0] | (p[1] << 8));
}

std::uint32_t get_u32(const std::uint8_t* p) {
    std::uint32_t v = 0;
    for (int i = 0; i < 4; ++i) v |= static_cast<std::uint32_t>(p[i]) << (8 * i);
    return v;
}

}  // namespace

std::size_t pack_imu(const ImuSample& s, std::uint8_t* out) {
    put_u32(out, s.t_us);
    for (int i = 0; i < 3; ++i) {
        put_u16(out + 4 + 2 * i, static_cast<std::uint16_t>(s.accel[i]));
        put_u16(out + 10 + 2 * i, static_cast<std::uint16_t>(s.gyro[i]));
    }
    return IMU_PAYLOAD_SIZE;
}

bool unpack_imu(const std::uint8_t* payload, std::size_t len, ImuSample& out) {
    if (len != IMU_PAYLOAD_SIZE) return false;
    out.t_us = get_u32(payload);
    for (int i = 0; i < 3; ++i) {
        out.accel[i] = static_cast<std::int16_t>(get_u16(payload + 4 + 2 * i));
        out.gyro[i] = static_cast<std::int16_t>(get_u16(payload + 10 + 2 * i));
    }
    return true;
}

}  // namespace telemetry
