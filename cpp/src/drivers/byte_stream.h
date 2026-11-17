// Minimal UART interface used by the GPS and radio drivers.
// The Teensy implementation wraps HardwareSerial (platform/teensy_uart.h).
#pragma once

#include <cstddef>
#include <cstdint>

namespace ap {

class ByteStream {
public:
    virtual ~ByteStream() = default;
    virtual void begin(uint32_t baud) = 0;
    virtual int available() = 0;  // bytes waiting to be read
    virtual int read() = 0;       // next byte, or -1
    virtual size_t write(const uint8_t* data, size_t len) = 0;
    virtual size_t write_space() = 0;  // bytes that can be written without blocking
};

}  // namespace ap
