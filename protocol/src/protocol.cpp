#include "telemetry/protocol.hpp"

namespace telemetry {

// ------------------------------------------------------------------ CRC-16
// CRC-16/CCITT-FALSE: polinom 0x1021, başlangıç 0xFFFF.
// Her bayt CRC'nin üst 8 bitine XOR'lanır, sonra 8 kez:
//   en üst bit 1 ise -> bir sola kaydır ve polinomla XOR'la
//   en üst bit 0 ise -> sadece bir sola kaydır
std::uint16_t crc16(const std::uint8_t* data, std::size_t len) {
    std::uint16_t crc = 0xFFFF;                                   // BOŞLUK 1
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= static_cast<std::uint16_t>(data[i] << 8);           // BOŞLUK 2
        for (int bit = 0; bit < 8; ++bit) {
            if (crc & 0x8000) {                                   // BOŞLUK 3
                crc = static_cast<std::uint16_t>((crc << 1) ^ 0x1021);   // BOŞLUK 4
            } else {
                crc = static_cast<std::uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

// ------------------------------------------------------------------ encode
// [AA][55][type][seq][len][payload ...][crc düşük][crc yüksek]
std::size_t encode_frame(std::uint8_t type, std::uint8_t seq,
                         const std::uint8_t* payload, std::size_t payload_len,
                         std::uint8_t* out, std::size_t out_size) {
    if (payload_len > MAX_PAYLOAD) return 0;
    const std::size_t total = OVERHEAD + payload_len ;                             // BOŞLUK 5
    if (out_size < total) return 0;

    out[0] = SYNC1;
    out[1] = SYNC2;
    out[2] = type;
    out[3] = seq;
    out[4] = static_cast<std::uint8_t>(payload_len);                                              // BOŞLUK 6
    for (std::size_t i = 0; i < payload_len; ++i) out[HEADER_SIZE + i] = payload[i];

    // CRC, sync baytlarını KAPSAMAZ: type'tan payload'un sonuna kadar.
    const std::uint16_t crc = crc16(out + 2, 3 + payload_len);                 // BOŞLUK 7
    out[HEADER_SIZE + payload_len] = static_cast<std::uint8_t>(crc & 0xFF);                      // BOŞLUK 8
    out[HEADER_SIZE + payload_len + 1] = static_cast<std::uint8_t>(crc >> 8);                  // BOŞLUK 9
    return total;
}

// ------------------------------------------------------------------ decode
DecodeStatus decode_frame(const std::uint8_t* buf, std::size_t buf_len, Frame& out) {
    if (buf_len < OVERHEAD) return DecodeStatus::TooShort;
    if (buf[0] != SYNC1 || buf[1] != SYNC2) return DecodeStatus::BadSync;                     // BOŞLUK 10

    const std::size_t len = buf[4];
    if (len > MAX_PAYLOAD) return DecodeStatus::BadLength;
    if (buf_len < OVERHEAD + len) return DecodeStatus::TooShort;                    // BOŞLUK 11

    // Gelen CRC: iki bayt, önce düşük sonra yüksek (little-endian).
    const std::uint16_t received = static_cast<std::uint16_t>(buf[HEADER_SIZE + len] | (buf[HEADER_SIZE + len + 1] << 8));   // BOŞLUK 12
    if (crc16(buf + 2, 3 + len) != received) return DecodeStatus::BadCrc;

    out.type = buf[2];
    out.seq = buf[3];
    out.len = static_cast<std::uint8_t>(len);
    for (std::size_t i = 0; i < len; ++i) out.payload[i] = buf[HEADER_SIZE + i];
    return DecodeStatus::Ok;
}

}  // namespace telemetry
