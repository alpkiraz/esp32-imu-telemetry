# esp32-imu-telemetry

IMU telemetry from an ESP32 to a PC over a CRC-checked binary protocol.
The ESP32 samples a 6-axis IMU at 100 Hz under FreeRTOS and streams framed
packets over USB serial; a Python parser on the PC resynchronises on any
byte stream, rejects corrupted frames and reports link statistics.

The same C++ protocol code is compiled for the ESP32 and for the PC tests,
and CI checks that the C++ encoder and the Python decoder agree byte for byte.

## Results (measured on hardware)

| Test | Result |
|---|---|
| 10-minute run | 60 004 IMU frames, 100.00 samples/s, **0 lost, 0 CRC errors**, 0 queue drops, 0 I2C errors |
| Sample timing (from the ESP32 timestamps) | dt mean 10.000 ms, std 0.005 ms, min 9.99 ms, max 10.01 ms |
| Board reset (EN pressed mid-stream) | 1 interruption detected, 397 bytes of boot text discarded, stream resumed by itself, 0 CRC errors |
| USB cable pulled mid-stream | PC program reports the disconnect and prints its summary instead of crashing |
| Sensor at rest, flat | accel z ≈ +1.00 g; gyro bias ≈ (−1.65, +1.09, +0.09) °/s, noise std 0.04–0.09 °/s |

Link load: one IMU frame is 23 bytes, so 100 Hz is about 2.3 kB/s, roughly
20 % of a 115 200 baud serial link.

## Architecture

```
ESP32 (core 1)                                                     PC
┌──────────────────────────┐   queue (32)   ┌─────────────────────┐  USB serial  ┌──────────────────────┐
│ sensor_task  (prio 3)    │ ─────────────> │ sender_task (prio 2)│ ───────────> │ StreamParser (Python)│
│ vTaskDelayUntil 10 ms    │   ImuSample    │ encode_frame + CRC  │  115200 baud │ resync, CRC check,   │
│ I2C burst read 14 bytes  │                │ status frame / 1 s  │              │ lost-frame count     │
└──────────────────────────┘                └─────────────────────┘              └──────────────────────┘
          ▲ I2C 400 kHz
     GY-521 IMU
```

- **sensor_task** wakes every 10 ms with `vTaskDelayUntil`, so the period does
  not drift with the time spent reading. It never blocks: if the queue is full,
  the sample is dropped and counted (`xQueueSend` with timeout 0), so a stalled
  serial link cannot disturb the sampling rate.
- **sender_task** packs samples into frames and writes them to the serial port.
  Once a second it also sends a status frame with the ESP32-side error counters
  (queue drops, I2C read errors), so the PC sees problems on both ends.
- The counters shared between the tasks are `std::atomic<uint32_t>`.

## Frame format

```
AA 55 | type | seq | len | payload (0..64 bytes) | CRC16 lo | CRC16 hi
```

- CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over `type, seq, len, payload`.
- Multi-byte fields are little-endian.
- `type 0x01` IMU sample: `uint32 t_us, int16 accel[3], int16 gyro[3]` (16 bytes).
- `type 0x02` status: `uint32 queue_drops, uint32 read_errors` (8 bytes).
- `seq` is an 8-bit counter shared by all frame types; gaps give the lost-frame count.

The parser buffers incoming chunks, searches for `AA 55`, and on a CRC failure
drops a single byte and searches again, so a false sync inside garbage cannot
swallow the real frame that follows. A sync byte split across two reads is kept.

## Repository layout

```
protocol/   C++ library (frame encode/decode, CRC, IMU payload), unit tests, make_stream tool
pc/         Python protocol + stream parser, live.py (live statistics from the serial port)
firmware/   PlatformIO project for the ESP32 (MPU driver, FreeRTOS tasks); uses protocol/ as a library
tests/      pytest: Python protocol, parser fault cases, C++/Python cross-check, live statistics
```

## Hardware and wiring

- ESP32 DevKit, 30 pins (ESP-WROOM-32, CP2102 USB-serial)
- GY-521 breakout with pre-soldered headers, one breadboard, jumper wires

| GY-521 | ESP32 |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SCL | GPIO22 |
| SDA | GPIO21 |

## Build and run

```bash
# C++ protocol and its tests (needs CMake and a C++17 compiler)
cmake -S protocol -B protocol/build
cmake --build protocol/build
ctest --test-dir protocol/build

# Python tests (the cross-check uses protocol/build/make_stream)
python -m venv .venv
.venv/Scripts/pip install -r requirements.txt     # Linux/macOS: .venv/bin/pip
.venv/Scripts/python -m pytest

# Firmware (PlatformIO); hold BOOT during "Connecting..." if the upload fails
pio run -d firmware -t upload

# Live statistics from the board (close any serial monitor first)
.venv/Scripts/python -m pc.live COM3 --seconds 600
```

## Limitations

- **The chip is an MPU6500, not an MPU6050.** My GY-521 board reports
  `WHO_AM_I = 0x70`. Its registers and scales match the MPU6050 for this use
  (±2 g, ±250 °/s); only the temperature formula differs. The driver accepts
  both IDs and uses the right formula for each.
- **The 8-bit sequence number cannot measure long gaps.** It wraps every 256
  frames (2.56 s) and restarts at 0 after a board reset. In the reset test the
  parser reported 45 lost frames, while about 98 were actually missing (the
  board was silent for ~1 s while rebooting). Resets are therefore detected from
  the timestamp gap (> 1 s) and reported as interruptions, not from `seq`.
- **No retransmission.** The link is one-way; corrupted frames are detected and
  dropped, not resent. That suits a live stream, where a fresh sample is more
  useful than a late one.
- The raw IMU data is not calibrated or filtered here; gyro bias is reported
  above, and fusion (e.g. a Kalman filter) is a separate step.
