// Minimal I2C interface used by our own drivers (MS5611, MS4525DO).
//
// The Teensy implementation wraps Wire (platform/teensy_i2c.h). Unit tests use
// a fake. Every call returns false on NACK/timeout so drivers can count errors.
#pragma once

#include <cstddef>
#include <cstdint>

namespace ap {

class I2cBus {
public:
    virtual ~I2cBus() = default;
    virtual bool write(uint8_t address, const uint8_t* data, size_t len) = 0;
    virtual bool read(uint8_t address, uint8_t* data, size_t len) = 0;
    // Write then read with a repeated start.
    virtual bool write_read(uint8_t address, const uint8_t* out, size_t out_len, uint8_t* in,
                            size_t in_len) = 0;

    bool write_byte(uint8_t address, uint8_t value) { return write(address, &value, 1); }
};

}  // namespace ap
