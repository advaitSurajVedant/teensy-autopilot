// V0 board wiring. The schematic is in docs/WIRING.md.
//
// The I2C and serial pins come with the port, so there is nothing to set for them here.
// The port is picked in app/flight_main.cpp and bench/bench_main.cpp.
//   Wire     18 SDA, 19 SCL  BNO085, MS5611, MS4525DO, VL53L1X
//   Serial1  0 RX, 1 TX      ELRS receiver (RadioMaster XR1 Nano)
//   Serial2  7 RX, 8 TX      GPS (Adafruit PA1010D)
//   SDIO     42 to 47        the Teensy's own microSD slot
#pragma once

#include <cstdint>

namespace ap::board {

// Rangefinder XSHUT (held low to keep the VL53L1X in reset).
constexpr uint8_t kRangeXshutPin = 32;

// Servo and ESC outputs, channels 1..12 in order (all PWM-capable pins).
constexpr int kServoChannels = 12;
constexpr uint8_t kServoPins[kServoChannels] = {2, 3, 4, 5, 6, 15, 22, 23, 28, 29, 36, 37};

}  // namespace ap::board
