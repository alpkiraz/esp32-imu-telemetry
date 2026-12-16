// Step 4b: read the MPU6050 and print physical values 10 times a second.
#include <Arduino.h>

#include "mpu6050.h"

constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;

// Scale factors for the ranges set in mpu_begin().
constexpr float ACCEL_LSB_PER_G = 16384.0f;    // BOŞLUK 9: +-2 g
constexpr float GYRO_LSB_PER_DPS = 131.0f;   // BOŞLUK 10: +-250 deg/s

void setup() {
    Serial.begin(115200);
    delay(500);
    while (!mpu_begin(SDA_PIN, SCL_PIN)) {
        const int who = mpu_who_am_i();
        if (who < 0) {
            Serial.println("MPU6050 cevap vermiyor: kablolari kontrol et...");
        } else {
            Serial.printf("Sensor cevap verdi ama WHO_AM_I = 0x%02X (0x68 ya da 0x70 bekleniyordu)\n", who);
        }
        delay(1000);
    }
    Serial.printf("Sensor hazir, WHO_AM_I = 0x%02X\n", mpu_who_am_i());
}

void loop() {
    MpuRaw r;
    if (!mpu_read(r)) {
        Serial.println("okuma hatasi");
        delay(100);
        return;
    }

    const float ax = r.accel[0] / ACCEL_LSB_PER_G;
    const float ay = r.accel[1] / ACCEL_LSB_PER_G;
    const float az = r.accel[2] / ACCEL_LSB_PER_G;
    const float gx = r.gyro[0] / GYRO_LSB_PER_DPS;
    const float gy = r.gyro[1] / GYRO_LSB_PER_DPS;
    const float gz = r.gyro[2] / GYRO_LSB_PER_DPS;
    const float temp_c = mpu_temp_c(r.temp);

    Serial.printf("ivme[g] x=%+5.2f y=%+5.2f z=%+5.2f | gyro[deg/s] x=%+7.2f y=%+7.2f z=%+7.2f | T=%.1f C\n",
                  ax, ay, az, gx, gy, gz, temp_c);
    delay(100);
}
