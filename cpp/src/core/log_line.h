// One CSV log line: "<stream>,<t_ms>,<field>,<field>,...\n".
//
// Every log stream also has a schema line "#schema,<stream>,t_ms,<names...>"
// so the host tools can split one serial capture into one CSV per stream.
// The Rust version writes the same format, with time as t_us, so tools/ works with both.
#pragma once

#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace ap {

class LogLine {
public:
    static constexpr size_t kCapacity = 256;

    LogLine() { clear(); }
    LogLine(const char* stream, uint32_t t_ms) { start(stream, t_ms); }

    void clear() {
        len_ = 0;
        buf_[0] = '\0';
        overflow_ = false;
    }

    LogLine& start(const char* stream, uint32_t t_ms) {
        clear();
        raw(stream);
        return u(t_ms);
    }

    // Field appenders. Each adds ",value".
    LogLine& u(uint32_t v) { return fmt(",%lu", static_cast<unsigned long>(v)); }
    LogLine& i(int32_t v) { return fmt(",%ld", static_cast<long>(v)); }
    LogLine& f(float v, int decimals = 3) { return fmt(",%.*f", decimals, static_cast<double>(v)); }
    LogLine& d(double v, int decimals = 7) { return fmt(",%.*f", decimals, v); }
    LogLine& s(const char* text) {
        raw(",");
        return raw(text);
    }

    // Appends text with no separator.
    LogLine& raw(const char* text) {
        const size_t n = strlen(text);
        if (len_ + n + 2 > kCapacity) {
            overflow_ = true;
            return *this;
        }
        memcpy(buf_ + len_, text, n);
        len_ += n;
        buf_[len_] = '\0';
        return *this;
    }

    LogLine& fmt(const char* format, ...) __attribute__((format(printf, 2, 3))) {
        va_list args;
        va_start(args, format);
        const size_t room = kCapacity - 2 - len_;  // keep space for "\n\0"
        const int n = vsnprintf(buf_ + len_, room + 1, format, args);
        va_end(args);
        if (n < 0 || static_cast<size_t>(n) > room) {
            overflow_ = true;
            buf_[len_] = '\0';
        } else {
            len_ += static_cast<size_t>(n);
        }
        return *this;
    }

    // Adds the trailing newline. Call once, last.
    const char* finish() {
        buf_[len_++] = '\n';
        buf_[len_] = '\0';
        return buf_;
    }

    const char* c_str() const { return buf_; }
    size_t size() const { return len_; }
    bool overflowed() const { return overflow_; }

private:
    char buf_[kCapacity];
    size_t len_ = 0;
    bool overflow_ = false;
};

}  // namespace ap
