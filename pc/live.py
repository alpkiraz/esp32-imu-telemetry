"""Live view of the ESP32 telemetry stream.

Usage (from the repository root):

    .venv\\Scripts\\python -m pc.live COM3                 # until Ctrl+C
    .venv\\Scripts\\python -m pc.live COM3 --seconds 60    # fixed duration, then a summary

Once a second it prints the sample rate, the timing between samples as
measured on the ESP32 (t_us), the link error counters from the parser, the
counters the ESP32 reports in its status frames, and the latest sample.
"""

from __future__ import annotations

import argparse
import statistics
import struct
import sys
import time
from dataclasses import dataclass, field

from pc.protocol import MSG_IMU, Frame, ImuSample, StreamParser, unpack_imu

MSG_STATUS = 0x02
STATUS_FORMAT = "<II"   # uint32 queue_drops, uint32 read_errors

# A gap this long between two samples is not jitter but an interruption
# (board reset, cable pulled). It is counted separately and kept out of the
# timing statistics, where a single 2 s gap would swamp thousands of 10 ms ones.
GAP_LIMIT_MS = 1000.0


def parse_status(payload: bytes) -> tuple[int, int]:
    return struct.unpack(STATUS_FORMAT, payload)


@dataclass
class LiveStats:
    """Everything the live view shows, fed one batch of frames at a time."""

    imu_frames: int = 0
    last_sample: ImuSample | None = None
    queue_drops: int = 0
    read_errors: int = 0
    dt_ms: list[float] = field(default_factory=list)   # gaps between samples, ESP32 clock
    interruptions: int = 0
    _last_t_us: int | None = None

    def update(self, frames: list[Frame]) -> None:
        for f in frames:
            if f.type == MSG_IMU:
                s = unpack_imu(f.payload)
                if self._last_t_us is not None:
                    # micros() wraps every ~71 minutes; unsigned subtraction handles it.
                    # After a reset t_us restarts near 0, which also lands here as a huge gap.
                    dt = ((s.t_us - self._last_t_us) & 0xFFFFFFFF) / 1000.0
                    if dt > GAP_LIMIT_MS:
                        self.interruptions += 1
                    else:
                        self.dt_ms.append(dt)
                self._last_t_us = s.t_us
                self.last_sample = s
                self.imu_frames += 1
            elif f.type == MSG_STATUS:
                self.queue_drops, self.read_errors = parse_status(f.payload)


def timing_summary(dt_ms: list[float]) -> str:
    if len(dt_ms) < 2:
        return "dt: (veri yok)"
    return (f"dt ort {statistics.mean(dt_ms):.3f} ms, std {statistics.stdev(dt_ms):.3f} ms, "
            f"min {min(dt_ms):.2f}, max {max(dt_ms):.2f}")


def run(port: str, seconds: float | None) -> int:
    import serial   # pyserial; imported here so the tests do not need it

    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 0.05
    # Keep DTR/RTS released: on this board they drive the reset and boot pins.
    ser.dtr = False
    ser.rts = False
    ser.open()

    parser = StreamParser()
    total = LiveStats()
    window = LiveStats()
    start = time.monotonic()
    next_report = start + 1.0
    try:
        while seconds is None or time.monotonic() - start < seconds:
            try:
                data = ser.read(4096)
            except serial.SerialException:
                print("\nSeri baglanti koptu (kablo cekildi mi?).")
                break
            frames = parser.feed(data)
            total.update(frames)
            window.update(frames)
            # Status counters are cumulative on the ESP32; keep the latest in both.
            window.queue_drops, window.read_errors = total.queue_drops, total.read_errors

            now = time.monotonic()
            if now >= next_report:
                st = parser.stats
                s = window.last_sample
                sample = (f"ivme z={s.accel_g[2]:+.2f} g, gyro x={s.gyro_dps[0]:+.2f} deg/s"
                          if s else "ornek yok")
                print(f"{window.imu_frames:4d} ornek/s | {timing_summary(window.dt_ms)} | "
                      f"CRC {st.crc_errors}, kayip {st.lost_frames}, cop {st.discarded_bytes} B, "
                      f"kesinti {total.interruptions} | "
                      f"ESP32: kuyruk tasmasi {total.queue_drops}, I2C hata {total.read_errors} | "
                      f"{sample}")
                window = LiveStats(_last_t_us=total._last_t_us)
                next_report += 1.0
    except KeyboardInterrupt:
        pass
    finally:
        try:
            ser.close()
        except serial.SerialException:
            pass

    elapsed = time.monotonic() - start
    st = parser.stats
    print("\n--- Ozet ---")
    print(f"sure {elapsed:.1f} s, IMU paketi {total.imu_frames} "
          f"({total.imu_frames / elapsed:.2f} ornek/s)")
    print(timing_summary(total.dt_ms))
    print(f"CRC hatasi {st.crc_errors}, kayip paket {st.lost_frames}, "
          f"atilan bayt {st.discarded_bytes}, gecersiz uzunluk {st.bad_length}")
    print(f"kesinti (>{GAP_LIMIT_MS:.0f} ms bosluk, orn. reset) {total.interruptions}")
    print(f"ESP32: kuyruk tasmasi {total.queue_drops}, I2C okuma hatasi {total.read_errors}")
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("port", help="serial port, e.g. COM3")
    ap.add_argument("--seconds", type=float, default=None, help="stop after this many seconds")
    args = ap.parse_args(argv)
    return run(args.port, args.seconds)


if __name__ == "__main__":
    sys.exit(main())
