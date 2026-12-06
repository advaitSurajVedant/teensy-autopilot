// Periodic "health" log lines: one per device with state, counters and the
// measured sample rate. The bench tool uses these for its pass/fail checks.
//
//   health,<t_ms>,<device>,<state>,<ok_count>,<error_count>,<rate_hz>
#pragma once

#include <cstddef>
#include <cstdint>

#include "drivers/device.h"
#include "services/log_output.h"

namespace ap {

constexpr const char* kHealthFields = "device,state,ok,errors,rate_hz";

class HealthReporter {
public:
    static constexpr size_t kMaxDevices = 12;

    void report(Device* const* devices, size_t count, uint32_t now_ms, LogOutput& out) {
        const float dt = (last_ms_ == 0) ? 0.0f : static_cast<float>(now_ms - last_ms_) / 1000.0f;
        for (size_t i = 0; i < count && i < kMaxDevices; ++i) {
            const Health& h = devices[i]->health();
            const float rate = dt > 0 ? static_cast<float>(h.ok_count() - last_ok_[i]) / dt : 0.0f;
            last_ok_[i] = h.ok_count();
            LogLine line("health", now_ms);
            line.s(devices[i]->name()).s(to_string(h.state())).u(h.ok_count()).u(h.error_count()).f(rate, 1);
            out.write(line);
        }
        last_ms_ = now_ms;
    }

private:
    uint32_t last_ms_ = 0;
    uint32_t last_ok_[kMaxDevices] = {};
};

// "#schema,<stream>,t_ms,<fields>" for one stream.
inline void write_schema(LogOutput& out, const char* stream, const char* fields) {
    LogLine line;
    line.raw("#schema,").raw(stream).raw(",t_ms,").raw(fields);
    out.write(line);
}

}  // namespace ap
