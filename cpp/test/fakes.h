// Fake hardware for host tests.
#pragma once

#include <cstring>
#include <deque>
#include <functional>
#include <string>
#include <vector>

#include "drivers/byte_stream.h"
#include "drivers/i2c_bus.h"
#include "services/log_output.h"

namespace fake {

// Scripted I2C device: a handler sees each transaction.
class I2c : public ap::I2cBus {
public:
    std::function<bool(uint8_t addr, const uint8_t* out, size_t out_len, uint8_t* in, size_t in_len)> handler;
    int transactions = 0;

    bool write(uint8_t a, const uint8_t* d, size_t n) override { return call(a, d, n, nullptr, 0); }
    bool read(uint8_t a, uint8_t* d, size_t n) override { return call(a, nullptr, 0, d, n); }
    bool write_read(uint8_t a, const uint8_t* o, size_t on, uint8_t* i, size_t in) override { return call(a, o, on, i, in); }

private:
    bool call(uint8_t a, const uint8_t* o, size_t on, uint8_t* i, size_t in) {
        ++transactions;
        return handler ? handler(a, o, on, i, in) : false;
    }
};

class Uart : public ap::ByteStream {
public:
    std::deque<uint8_t> rx;
    std::vector<uint8_t> tx;
    uint32_t baud = 0;
    int begins = 0;
    size_t space = 4096;

    void begin(uint32_t b) override {
        baud = b;
        ++begins;
    }
    int available() override { return static_cast<int>(rx.size()); }
    int read() override {
        if (rx.empty()) return -1;
        const int c = rx.front();
        rx.pop_front();
        return c;
    }
    size_t write(const uint8_t* d, size_t n) override {
        tx.insert(tx.end(), d, d + n);
        return n;
    }
    size_t write_space() override { return space; }
    void feed(const std::string& s) { rx.insert(rx.end(), s.begin(), s.end()); }
    void feed(const uint8_t* d, size_t n) { rx.insert(rx.end(), d, d + n); }
};

class Log : public ap::LogOutput {
public:
    using LogOutput::write;
    std::string text;
    void write(const char* t, size_t n) override { text.append(t, n); }
    bool contains(const char* s) const { return text.find(s) != std::string::npos; }
};

}  // namespace fake
