// Where log lines go. Bench firmware writes straight to USB; the flight
// firmware hands lines to the logger tasks (USB + SD) through queues.
#pragma once

#include <cstddef>
#include <cstring>

#include "core/log_line.h"

namespace ap {

class LogOutput {
public:
    virtual ~LogOutput() = default;
    virtual void write(const char* text, size_t len) = 0;

    void write(const char* text) { write(text, strlen(text)); }
    void write(LogLine& line) {
        if (line.size() == 0 || line.c_str()[line.size() - 1] != '\n') line.finish();
        write(line.c_str(), line.size());
    }
};

// Discards everything (host tests, or before logging is set up).
class NullLog : public LogOutput {
public:
    void write(const char*, size_t) override {}
};

}  // namespace ap
