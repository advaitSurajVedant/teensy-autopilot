// SD card check, standalone (see ../../test_bench/src/sd_check.h for what it does).
// Commands: Enter = run again, s = SPI-mode probe only.
#include <Arduino.h>
#include <SdFat.h>  // PlatformIO only looks for libraries in this file, not in sd_check.h
#include "../../test_bench/src/sd_check.h"

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) {}
  delay(200);
  sdc::runAll(false);
}

void loop() {
  static uint32_t lastRun = millis();
  if (Serial.available()) {
    char c = Serial.read();
    delay(5);
    while (Serial.available()) Serial.read();
    if (c == 's' || c == 'S') {
      sdc::spiProbe();
      sdc::spiTouched = true;
    } else {
      sdc::runAll(false);
    }
    lastRun = millis();
  }
  // Keep retrying while there's no card at all, so you can push it in and watch.
  if (sdc::waitingForCard && millis() - lastRun > 3000) {
    lastRun = millis();
    Serial.println("\n(retry)");
    sdc::runAll(true);
  }
}
