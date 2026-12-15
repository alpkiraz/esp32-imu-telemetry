// Telemetry packet protocol shared by the ESP32 firmware and the PC tools.
//
// Frame layout (all multi-byte fields little-endian):
//
//   offset  size  field
//   0       1     sync 1 = 0xAA
//   1       1     sync 2 = 0x55
//   2       1     type     (what the payload is, e.g. MSG_IMU)
//   3       1     seq      (counts 0..255 and wraps; gaps reveal lost frames)
//   4       1     len      (payload length in bytes, 0..MAX_PAYLOAD)
//   5       len   payload
//   5+len   2     crc      CRC-16/CCITT-FALSE over type, seq, len and payload
//
// Embedded-friendly: no heap allocation, no exceptions, caller owns all buffers.
#pragma once

#include <cstddef>
#include <cstdint>

namespace telemetry {

constexpr std::uint8_t SYNC1 = 0xAA;
constexpr std::uint8_t SYNC2 = 0x55;

constexpr std::size_t HEADER_SIZE = 5;   // sync1, sync2, type, seq, len
constexpr std::size_t CRC_SIZE = 2;
constexpr std::size_t OVERHEAD = HEADER_SIZE + CRC_SIZE;   // 7
constexpr std::size_t MAX_PAYLOAD = 64;
constexpr std::size_t MAX_FRAME_SIZE = OVERHEAD + MAX_PAYLOAD;   // 71

// CRC-16/CCITT-FALSE: polynomial 0x1021, initial value 0xFFFF,
// no reflection, no final XOR. Check value: crc16("123456789") == 0x29B1.
std::uint16_t crc16(const std::uint8_t* data, std::size_t len);

// Builds one frame into `out`. Returns the frame length in bytes,
// or 0 if the payload is longer than MAX_PAYLOAD or `out` is too small.
std::size_t encode_frame(std::uint8_t type, std::uint8_t seq,
                         const std::uint8_t* payload, std::size_t payload_len,
                         std::uint8_t* out, std::size_t out_size);

enum class DecodeStatus {
    Ok,
    TooShort,    // fewer bytes than the frame needs
    BadSync,     // first two bytes are not 0xAA 0x55
    BadLength,   // len field is larger than MAX_PAYLOAD
    BadCrc,      // checksum does not match: the frame was corrupted
};

struct Frame {
    std::uint8_t type = 0;
    std::uint8_t seq = 0;
    std::uint8_t len = 0;
    std::uint8_t payload[MAX_PAYLOAD] = {};
};

// Checks one frame that starts at buf[0]. On Ok, fills `out`.
DecodeStatus decode_frame(const std::uint8_t* buf, std::size_t buf_len, Frame& out);

}  // namespace telemetry
