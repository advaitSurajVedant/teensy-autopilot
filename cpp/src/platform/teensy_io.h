// Teensy implementations of the small hardware interfaces the drivers use.
// This is the only place that touches Wire/HardwareSerial for our own drivers.
#pragma once

#ifdef ARDUINO

#include <Arduino.h>
#include <Wire.h>

#include "drivers/byte_stream.h"
#include "drivers/i2c_bus.h"

namespace ap {

// Wire already times out after ~50 ms on the Teensy 4 (and on clock-stretch
// timeouts), so a missing or stuck sensor returns false instead of hanging.
class TeensyI2c : public I2cBus {
public:
    explicit TeensyI2c(TwoWire& wire) : wire_(wire) {}

    void begin(uint32_t clock_hz) {
        wire_.begin();
        wire_.setClock(clock_hz);
    }

    bool write(uint8_t address, const uint8_t* data, size_t len) override {
        wire_.beginTransmission(address);
        wire_.write(data, len);
        return wire_.endTransmission() == 0;
    }

    bool read(uint8_t address, uint8_t* data, size_t len) override {
        if (wire_.requestFrom(address, static_cast<uint8_t>(len)) != len) {
            while (wire_.available()) wire_.read();
            return false;
        }
        for (size_t i = 0; i < len; ++i) data[i] = static_cast<uint8_t>(wire_.read());
        return true;
    }

    bool write_read(uint8_t address, const uint8_t* out, size_t out_len, uint8_t* in,
                    size_t in_len) override {
        wire_.beginTransmission(address);
        wire_.write(out, out_len);
        if (wire_.endTransmission(false) != 0) return false;  // repeated start
        return read(address, in, in_len);
    }

private:
    TwoWire& wire_;
};

class TeensyUart : public ByteStream {
public:
    // rx/tx buffers are added to the core's small default buffers so a busy
    // task can't lose bytes at 460800 baud.
    TeensyUart(HardwareSerialIMXRT& port, uint8_t* rx_buf, size_t rx_size, uint8_t* tx_buf, size_t tx_size)
        : port_(port) {
        if (rx_buf) port_.addMemoryForRead(rx_buf, rx_size);
        if (tx_buf) port_.addMemoryForWrite(tx_buf, tx_size);
    }

    void begin(uint32_t baud) override {
        port_.end();
        port_.begin(baud);
    }
    int available() override { return port_.available(); }
    int read() override { return port_.read(); }
    size_t write(const uint8_t* data, size_t len) override { return port_.write(data, len); }
    size_t write_space() override { return static_cast<size_t>(port_.availableForWrite()); }

private:
    HardwareSerialIMXRT& port_;
};

}  // namespace ap

#endif  // ARDUINO
