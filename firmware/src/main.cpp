// Step 3a: prove the toolchain works end to end.
// Prints a line every 500 ms over USB serial and blinks the on-board LED.
#include <Arduino.h>

constexpr int LED_PIN = 2;   // on-board blue LED on most 30-pin DevKit boards

void setup() {
    Serial.begin(115200);
    pinMode(LED_PIN, OUTPUT);
    delay(500);   // give the PC time to open the port
    Serial.println("esp32-telemetri: merhaba!");
    Serial.printf("CPU %u MHz, flash %u MB\n",
                  static_cast<unsigned>(getCpuFrequencyMhz()),
                  static_cast<unsigned>(ESP.getFlashChipSize() / (1024 * 1024)));
}

void loop() {
    static uint32_t n = 0;
    digitalWrite(LED_PIN, n % 2);
    Serial.printf("tick %lu  t=%lu ms\n",
                  static_cast<unsigned long>(n), static_cast<unsigned long>(millis()));
    ++n;
    delay(500);
}
