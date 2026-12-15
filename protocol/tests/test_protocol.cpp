// Minimal C++ tests, no framework. Exit code 0 = all passed.
// Expected byte values were computed independently with Python's
// binascii.crc_hqx(data, 0xFFFF) and struct.pack('<I6h', ...).
#include <cstdio>
#include <cstring>

#include "telemetry/imu_sample.hpp"
#include "telemetry/protocol.hpp"

using namespace telemetry;

static int failures = 0;
static int checks = 0;

#define CHECK(cond)                                                     \
    do {                                                                \
        ++checks;                                                       \
        if (!(cond)) {                                                  \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
            ++failures;                                                 \
        }                                                               \
    } while (0)

static bool bytes_equal(const std::uint8_t* a, const std::uint8_t* b, std::size_t n) {
    return std::memcmp(a, b, n) == 0;
}

// ---------------------------------------------------------------- CRC-16

static void test_crc_check_value() {
    // The standard check value every CRC-16/CCITT-FALSE implementation must give.
    const char* text = "123456789";
    CHECK(crc16(reinterpret_cast<const std::uint8_t*>(text), 9) == 0x29B1);
}

static void test_crc_of_nothing_is_initial_value() {
    CHECK(crc16(nullptr, 0) == 0xFFFF);
}

static void test_crc_changes_when_one_bit_flips() {
    std::uint8_t data[] = {0x01, 0x07, 0x03, 0x01, 0x02, 0x03};
    const std::uint16_t good = crc16(data, sizeof data);
    data[4] ^= 0x01;
    CHECK(crc16(data, sizeof data) != good);
}

// ---------------------------------------------------------------- encode

static void test_encode_known_frame() {
    const std::uint8_t payload[] = {0x01, 0x02, 0x03};
    std::uint8_t out[MAX_FRAME_SIZE];
    const std::size_t n = encode_frame(MSG_IMU, 7, payload, 3, out, sizeof out);
    const std::uint8_t expected[] = {0xAA, 0x55, 0x01, 0x07, 0x03,
                                     0x01, 0x02, 0x03, 0x89, 0xD6};
    CHECK(n == sizeof expected);
    CHECK(bytes_equal(out, expected, sizeof expected));
}

static void test_encode_empty_payload() {
    std::uint8_t out[MAX_FRAME_SIZE];
    const std::size_t n = encode_frame(MSG_IMU, 0, nullptr, 0, out, sizeof out);
    const std::uint8_t expected[] = {0xAA, 0x55, 0x01, 0x00, 0x00, 0xAC, 0xFB};
    CHECK(n == OVERHEAD);
    CHECK(bytes_equal(out, expected, sizeof expected));
}

static void test_encode_rejects_long_payload() {
    std::uint8_t payload[MAX_PAYLOAD + 1] = {};
    std::uint8_t out[MAX_FRAME_SIZE + 1];
    CHECK(encode_frame(MSG_IMU, 0, payload, MAX_PAYLOAD + 1, out, sizeof out) == 0);
}

static void test_encode_rejects_small_buffer() {
    const std::uint8_t payload[] = {0x01, 0x02, 0x03};
    std::uint8_t out[9];   // needs 10
    CHECK(encode_frame(MSG_IMU, 0, payload, 3, out, sizeof out) == 0);
}

static void test_encode_max_payload_fits() {
    std::uint8_t payload[MAX_PAYLOAD];
    for (std::size_t i = 0; i < MAX_PAYLOAD; ++i) payload[i] = static_cast<std::uint8_t>(i);
    std::uint8_t out[MAX_FRAME_SIZE];
    CHECK(encode_frame(MSG_IMU, 0, payload, MAX_PAYLOAD, out, sizeof out) == MAX_FRAME_SIZE);
}

// ---------------------------------------------------------------- decode

static void test_round_trip() {
    const std::uint8_t payload[] = {0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0xAA, 0x55};
    std::uint8_t buf[MAX_FRAME_SIZE];
    const std::size_t n = encode_frame(0x42, 200, payload, sizeof payload, buf, sizeof buf);
    Frame f;
    CHECK(decode_frame(buf, n, f) == DecodeStatus::Ok);
    CHECK(f.type == 0x42);
    CHECK(f.seq == 200);
    CHECK(f.len == sizeof payload);
    CHECK(bytes_equal(f.payload, payload, sizeof payload));
}

static void test_decode_every_single_bit_flip_is_caught() {
    // Flip each bit after the sync bytes, one at a time. Every corruption must
    // be rejected; none may come back as Ok.
    const std::uint8_t payload[] = {0x10, 0x20, 0x30, 0x40};
    std::uint8_t good[MAX_FRAME_SIZE];
    const std::size_t n = encode_frame(MSG_IMU, 5, payload, sizeof payload, good, sizeof good);
    int caught = 0;
    int total = 0;
    for (std::size_t byte = 2; byte < n; ++byte) {
        for (int bit = 0; bit < 8; ++bit) {
            std::uint8_t bad[MAX_FRAME_SIZE];
            std::memcpy(bad, good, n);
            bad[byte] ^= static_cast<std::uint8_t>(1 << bit);
            Frame f;
            ++total;
            if (decode_frame(bad, n, f) != DecodeStatus::Ok) ++caught;
        }
    }
    CHECK(caught == total);
}

static void test_decode_bad_crc() {
    const std::uint8_t payload[] = {0x01, 0x02, 0x03};
    std::uint8_t buf[MAX_FRAME_SIZE];
    const std::size_t n = encode_frame(MSG_IMU, 7, payload, 3, buf, sizeof buf);
    buf[6] ^= 0xFF;   // corrupt the middle payload byte
    Frame f;
    CHECK(decode_frame(buf, n, f) == DecodeStatus::BadCrc);
}

static void test_decode_bad_sync() {
    std::uint8_t buf[MAX_FRAME_SIZE];
    const std::size_t n = encode_frame(MSG_IMU, 0, nullptr, 0, buf, sizeof buf);
    buf[1] = 0x00;
    Frame f;
    CHECK(decode_frame(buf, n, f) == DecodeStatus::BadSync);
}

static void test_decode_too_short() {
    const std::uint8_t payload[] = {0x01, 0x02, 0x03};
    std::uint8_t buf[MAX_FRAME_SIZE];
    const std::size_t n = encode_frame(MSG_IMU, 7, payload, 3, buf, sizeof buf);
    Frame f;
    CHECK(decode_frame(buf, 3, f) == DecodeStatus::TooShort);       // not even a header
    CHECK(decode_frame(buf, n - 1, f) == DecodeStatus::TooShort);   // CRC cut off
}

static void test_decode_bad_length() {
    std::uint8_t buf[MAX_FRAME_SIZE + 10] = {SYNC1, SYNC2, MSG_IMU, 0, 65};
    Frame f;
    CHECK(decode_frame(buf, sizeof buf, f) == DecodeStatus::BadLength);
}

// ---------------------------------------------------------------- IMU payload

static void test_pack_imu_known_bytes() {
    ImuSample s;
    s.t_us = 123456;
    s.accel[0] = -1;
    s.accel[1] = 2;
    s.accel[2] = 16384;   // 1 g at the +-2 g range
    s.gyro[0] = -32768;
    s.gyro[1] = 32767;
    s.gyro[2] = 0;
    std::uint8_t out[IMU_PAYLOAD_SIZE];
    CHECK(pack_imu(s, out) == IMU_PAYLOAD_SIZE);
    const std::uint8_t expected[] = {0x40, 0xE2, 0x01, 0x00, 0xFF, 0xFF, 0x02, 0x00,
                                     0x00, 0x40, 0x00, 0x80, 0xFF, 0x7F, 0x00, 0x00};
    CHECK(bytes_equal(out, expected, sizeof expected));
}

static void test_imu_round_trip_through_frame() {
    ImuSample s;
    s.t_us = 4000000000u;
    s.accel[0] = -12000; s.accel[1] = 300; s.accel[2] = 16500;
    s.gyro[0] = -5; s.gyro[1] = 131; s.gyro[2] = -32768;

    std::uint8_t payload[IMU_PAYLOAD_SIZE];
    pack_imu(s, payload);
    std::uint8_t buf[MAX_FRAME_SIZE];
    const std::size_t n = encode_frame(MSG_IMU, 9, payload, sizeof payload, buf, sizeof buf);

    Frame f;
    CHECK(decode_frame(buf, n, f) == DecodeStatus::Ok);
    ImuSample back;
    CHECK(unpack_imu(f.payload, f.len, back));
    CHECK(back.t_us == s.t_us);
    for (int i = 0; i < 3; ++i) {
        CHECK(back.accel[i] == s.accel[i]);
        CHECK(back.gyro[i] == s.gyro[i]);
    }
}

static void test_unpack_rejects_wrong_length() {
    std::uint8_t payload[IMU_PAYLOAD_SIZE] = {};
    ImuSample s;
    CHECK(!unpack_imu(payload, IMU_PAYLOAD_SIZE - 1, s));
}

int main() {
    test_crc_check_value();
    test_crc_of_nothing_is_initial_value();
    test_crc_changes_when_one_bit_flips();
    test_encode_known_frame();
    test_encode_empty_payload();
    test_encode_rejects_long_payload();
    test_encode_rejects_small_buffer();
    test_encode_max_payload_fits();
    test_round_trip();
    test_decode_every_single_bit_flip_is_caught();
    test_decode_bad_crc();
    test_decode_bad_sync();
    test_decode_too_short();
    test_decode_bad_length();
    test_pack_imu_known_bytes();
    test_imu_round_trip_through_frame();
    test_unpack_rejects_wrong_length();

    if (failures == 0) {
        std::printf("All %d checks passed.\n", checks);
        return 0;
    }
    std::printf("%d of %d checks failed.\n", failures, checks);
    return 1;
}
