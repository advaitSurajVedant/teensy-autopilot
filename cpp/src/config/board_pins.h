// V0 board wiring (Autopilot V0 overview deck, "Teensy pin allocation").
// Change wiring here and nowhere else.
#pragma once

#include <cstdint>

namespace ap::board {

// GPS, J4: Adafruit Mini GPS (PA1010D) on hardware Serial1 (RX1 = 0, TX1 = 1).
constexpr uint8_t kGpsRxPin = 0;
constexpr uint8_t kGpsTxPin = 1;

// ELRS receiver, J3: RadioMaster XR1 Nano (MAVLink) on Serial2 (RX2 = 7, TX2 = 8).
constexpr uint8_t kRadioRxPin = 7;
constexpr uint8_t kRadioTxPin = 8;

// I2C sensors, J5-J8: BNO085, MS5611, MS4525DO, VL53L1X on Wire (SDA = 18, SCL = 19).
constexpr uint8_t kI2cSdaPin = 18;
constexpr uint8_t kI2cSclPin = 19;

// Rangefinder enable (VL53L1X XSHUT), J8 pin 4.
constexpr uint8_t kRangeXshutPin = 32;

// Actuator header J10, channels 1..12 in order (all PWM-capable pins).
constexpr int kServoChannels = 12;
constexpr uint8_t kServoPins[kServoChannels] = {2, 3, 4, 5, 6, 15, 22, 23, 28, 29, 36, 37};

// microSD: the Teensy's built-in SDIO slot (pins 42-47), no wiring needed.

}  // namespace ap::board
