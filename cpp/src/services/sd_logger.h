// microSD (built-in SDIO slot) logging and parameter storage.
//
// Each boot opens a new LOG0000.CSV, LOG0001.CSV, ... and writes the same
// lines that go to USB. PARAMS.TXT holds saved parameters ("name=value").
// Only one task may use an SdLogger.
#pragma once

#include <cstddef>
#include <cstdint>

#include "core/log_line.h"
#include "core/params.h"
#include "services/log_output.h"

namespace ap {

struct SdStats {
    static constexpr const char* kStream = "sd";
    static constexpr const char* kFields = "ok,bytes,kbps,max_write_us,errors,dropped";
    uint32_t t_ms = 0;
    bool ok = false;
    uint32_t bytes = 0;
    float kbps = 0;
    uint32_t max_write_us = 0;
    uint32_t errors = 0;
    uint32_t dropped = 0;  // filled in by whoever feeds the logger (queue overflow)
    void log(LogLine& l) const { l.start(kStream, t_ms).u(ok).u(bytes).f(kbps, 1).u(max_write_us).u(errors).u(dropped); }
};

struct SdConfig {
    int32_t enabled = 1;
    int32_t flush_ms = 1000;  // data reaches the card at least this often
};

class SdLogger {
public:
    explicit SdLogger(SdConfig& config) : config_(config) {}

    // Mounts the card and opens a new log file. Safe to call again after a failure.
    bool begin();
    bool ok() const { return ok_; }
    const char* file_name() const { return file_name_; }

    // Returns false (and latches !ok) on a write error.
    bool write(const char* data, size_t len);
    void flush_if_due(uint32_t now_ms);

    bool save_params(const ParamRegistry& params);
    // Applies PARAMS.TXT; reports each line it could not apply. Returns lines applied.
    int load_params(ParamRegistry& params, LogOutput& report);

    // Stats since the previous call (kbps and max_write_us reset each time).
    SdStats take_stats(uint32_t now_ms);

    // Bench helper: write `bytes` to a scratch file, read it back, compare.
    bool self_test(uint32_t bytes, float& write_kbps, float& read_kbps);

private:
    void card_error();

    SdConfig& config_;
    bool ok_ = false;
    bool mounted_ = false;
    char file_name_[16] = {};
    uint32_t bytes_ = 0, interval_bytes_ = 0;
    uint32_t errors_ = 0;
    uint32_t max_write_us_ = 0;
    uint32_t last_flush_ms_ = 0;
    uint32_t last_stats_ms_ = 0;
};

}  // namespace ap
