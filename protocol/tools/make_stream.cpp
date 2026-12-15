// Prints a stream of N IMU frames as one line of hex.
// Python uses it to check that the C++ and Python encoders give the same bytes.
//
// Usage: make_stream N
// Sample k: t_us = 1000k, accel = (7k - 300, -5k, 16384), gyro = (3k, -11k, k - 128),
//           seq = k mod 256. Keep N <= 2900 so the values stay inside int16.
#include <cstdio>
#include <cstdlib>

#include "telemetry/imu_sample.hpp"
#include "telemetry/protocol.hpp"

using namespace telemetry;

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: make_stream N\n");
        return 2;
    }
    const long n = std::strtol(argv[1], nullptr, 10);
    if (n < 0 || n > 2900) {
        std::fprintf(stderr, "N must be in 0..2900\n");
        return 2;
    }

    for (long k = 0; k < n; ++k) {
        ImuSample s;
        s.t_us = static_cast<std::uint32_t>(1000 * k);
        s.accel[0] = static_cast<std::int16_t>(7 * k - 300);
        s.accel[1] = static_cast<std::int16_t>(-5 * k);
        s.accel[2] = 16384;
        s.gyro[0] = static_cast<std::int16_t>(3 * k);
        s.gyro[1] = static_cast<std::int16_t>(-11 * k);
        s.gyro[2] = static_cast<std::int16_t>(k - 128);

        std::uint8_t payload[IMU_PAYLOAD_SIZE];
        pack_imu(s, payload);
        std::uint8_t frame[MAX_FRAME_SIZE];
        const std::size_t len = encode_frame(MSG_IMU, static_cast<std::uint8_t>(k & 0xFF),
                                             payload, sizeof payload, frame, sizeof frame);
        for (std::size_t i = 0; i < len; ++i) std::printf("%02x", frame[i]);
    }
    std::printf("\n");
    return 0;
}
