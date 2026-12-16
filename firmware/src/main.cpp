// Step 5: stream IMU samples as CRC-checked frames, with two FreeRTOS tasks.
//
//   sensor_task (priority 3) --- queue of ImuSample ---> sender_task (priority 2) ---> USB serial
//
// sensor_task wakes exactly every 10 ms (100 Hz) and must never block, so the
// sampling rate stays steady even if the serial link stalls. If the queue is
// full, the sample is dropped and counted instead of delaying the next read.
// Once a second sender_task also sends a status frame with those counters.
#include <Arduino.h>

#include <atomic>

#include "mpu6050.h"
#include "telemetry/imu_sample.hpp"
#include "telemetry/protocol.hpp"

using namespace telemetry;

constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;

constexpr uint32_t SAMPLE_PERIOD_MS = 10;   // 100 Hz
constexpr int QUEUE_LENGTH = 32;            // 320 ms of samples
constexpr uint8_t MSG_STATUS = 0x02;
constexpr std::size_t STATUS_PAYLOAD_SIZE = 8;   // uint32 queue_drops, uint32 read_errors

QueueHandle_t sample_queue = nullptr;

// Written by sensor_task, read by sender_task. std::atomic makes each
// increment and read indivisible, so the two tasks never see a half-updated value.
std::atomic<uint32_t> queue_drops{0};
std::atomic<uint32_t> read_errors{0};

void sensor_task(void*) {
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        // Sleeps until exactly 10 ms after the previous wake-up, so time spent
        // reading the sensor does not add up into drift (unlike vTaskDelay).
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));   // BOŞLUK 1

        MpuRaw r;
        if (!mpu_read(r)) {
            ++read_errors;
            continue;
        }

        ImuSample s;
        s.t_us = micros();   // BOŞLUK 2
        for (int i = 0; i < 3; ++i) {
            s.accel[i] = r.accel[i];
            s.gyro[i] = r.gyro[i];
        }

        // Timeout 0: never wait. A full queue costs one sample, not the timing.
        if (xQueueSend(sample_queue, &s, 0) != pdTRUE) ++queue_drops;   // BOŞLUK 3
    }
}

void put_u32(uint8_t* p, uint32_t v) {
    for (int i = 0; i < 4; ++i) p[i] = static_cast<uint8_t>(v >> (8 * i));
}

void sender_task(void*) {
    uint8_t seq = 0;
    uint8_t payload[IMU_PAYLOAD_SIZE];
    uint8_t frame[MAX_FRAME_SIZE];
    uint32_t next_status_ms = millis() + 1000;

    for (;;) {
        ImuSample s;
        // Waits up to 100 ms for a sample, then checks whether a status frame is due.
        if (xQueueReceive(sample_queue, &s, pdMS_TO_TICKS(100)) == pdTRUE) {   // BOŞLUK 4
            pack_imu(s, payload);
            const std::size_t n = encode_frame(MSG_IMU, seq++ , payload, sizeof payload,   // BOŞLUK 5
                                               frame, sizeof frame);
            Serial.write(frame, n);   // BOŞLUK 6
        }

        if (static_cast<int32_t>(millis() - next_status_ms) >= 0) {
            uint8_t status[STATUS_PAYLOAD_SIZE];
            put_u32(status, queue_drops.load());
            put_u32(status + 4, read_errors.load());
            const std::size_t n = encode_frame(MSG_STATUS, seq++, status, sizeof status,
                                               frame, sizeof frame);
            Serial.write(frame, n);
            next_status_ms += 1000;
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);
    // Plain text before the stream starts. The PC parser has to skip it as noise.
    Serial.println("esp32-telemetri: sensor bekleniyor...");
    while (!mpu_begin(SDA_PIN, SCL_PIN)) delay(1000);
    Serial.println("esp32-telemetri: akis basliyor");

    sample_queue = xQueueCreate(QUEUE_LENGTH, sizeof(ImuSample));   // BOŞLUK 7

    // Core 1 is where the Arduino loop runs; the WiFi stack (unused here) lives on core 0.
    xTaskCreatePinnedToCore(sensor_task, "sensor", 4096, nullptr, 3, nullptr, 1);   // BOŞLUK 8
    xTaskCreatePinnedToCore(sender_task, "sender", 4096, nullptr, 2, nullptr, 1);
}

void loop() {
    vTaskDelete(nullptr);   // all work happens in the two tasks above
}
