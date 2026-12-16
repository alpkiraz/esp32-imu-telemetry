"""The live view's bookkeeping, tested without a serial port."""

import struct

from pc.live import MSG_STATUS, LiveStats, parse_status, timing_summary
from pc.protocol import MSG_IMU, ImuSample, StreamParser, encode_frame, pack_imu


def imu_frame(seq, t_us):
    return encode_frame(MSG_IMU, seq, pack_imu(ImuSample(t_us, (0, 0, 16384), (131, 0, 0))))


def test_status_payload_round_trip():
    assert parse_status(struct.pack("<II", 7, 3)) == (7, 3)


def test_live_stats_counts_samples_and_gaps():
    p = StreamParser()
    stats = LiveStats()
    stream = b"esp32-telemetri: akis basliyor\r\n"   # text before the stream is noise
    stream += b"".join(imu_frame(k, 1_000_000 + 10_000 * k) for k in range(5))
    stream += encode_frame(MSG_STATUS, 5, struct.pack("<II", 2, 1))
    stats.update(p.feed(stream))

    assert stats.imu_frames == 5
    assert stats.dt_ms == [10.0, 10.0, 10.0, 10.0]
    assert (stats.queue_drops, stats.read_errors) == (2, 1)
    assert stats.last_sample.accel_g[2] == 1.0
    assert p.stats.discarded_bytes > 0 and p.stats.crc_errors == 0


def test_timestamp_wraparound():
    p = StreamParser()
    stats = LiveStats()
    stats.update(p.feed(imu_frame(0, 0xFFFFFFFF - 4_999) + imu_frame(1, 5_000)))
    assert stats.dt_ms == [10.0]


def test_timing_summary_needs_two_gaps():
    assert "veri yok" in timing_summary([10.0])
    assert "ort 10.000 ms" in timing_summary([10.0, 10.0, 10.0])
