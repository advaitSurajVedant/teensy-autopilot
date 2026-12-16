#include "services/sd_logger.h"

#ifdef ARDUINO

#include <Arduino.h>
#include <SD.h>

#include "core/time.h"

namespace ap {

namespace {
File g_log;  // only touched by the task that owns the SdLogger
constexpr const char* kParamsFile = "PARAMS.TXT";
}  // namespace

// The next begin() starts the card from scratch: it may have been taken out or swapped.
void SdLogger::card_error() {
    ++errors_;
    ok_ = false;
    mounted_ = false;
}

bool SdLogger::begin() {
    ok_ = false;
    if (!config_.enabled) return false;
    if (g_log) g_log.close();
    if (!mounted_) mounted_ = SD.begin(BUILTIN_SDCARD);
    if (!mounted_) {
        ++errors_;
        return false;
    }
    for (int i = 0; i < 10000; ++i) {
        snprintf(file_name_, sizeof(file_name_), "LOG%04d.CSV", i);
        if (!SD.exists(file_name_)) {
            g_log = SD.open(file_name_, FILE_WRITE_BEGIN);
            ok_ = static_cast<bool>(g_log);
            break;
        }
    }
    if (!ok_) card_error();
    last_flush_ms_ = millis();
    return ok_;
}

bool SdLogger::write(const char* data, size_t len) {
    if (!ok_) return false;
    const uint32_t start = micros();
    const size_t written = g_log.write(reinterpret_cast<const uint8_t*>(data), len);
    const uint32_t took = micros() - start;
    if (took > max_write_us_) max_write_us_ = took;
    if (written != len) {
        card_error();  // the sd task calls begin() again every 5 s
        return false;
    }
    bytes_ += len;
    interval_bytes_ += len;
    return true;
}

void SdLogger::flush_if_due(uint32_t now_ms) {
    if (!ok_ || elapsed(now_ms, last_flush_ms_) < static_cast<uint32_t>(config_.flush_ms)) return;
    last_flush_ms_ = now_ms;
    const uint32_t start = micros();
    g_log.flush();
    const uint32_t took = micros() - start;
    if (took > max_write_us_) max_write_us_ = took;
    if (g_log.getWriteError()) card_error();
}

bool SdLogger::save_params(const ParamRegistry& params) {
    if (!mounted_) return false;
    SD.remove(kParamsFile);
    File f = SD.open(kParamsFile, FILE_WRITE_BEGIN);
    if (!f) return false;
    f.println("# saved parameters, name=value (edit freely; unknown names are reported)");
    char line[48];
    bool ok = true;
    for (size_t i = 0; i < params.count(); ++i) {
        const size_t n = params.format_line(params.at(i), line, sizeof(line));
        ok = ok && n > 0 && f.write(reinterpret_cast<const uint8_t*>(line), n) == n;
    }
    f.close();
    return ok;
}

int SdLogger::load_params(ParamRegistry& params, LogOutput& report) {
    if (!mounted_) mounted_ = SD.begin(BUILTIN_SDCARD);
    if (!mounted_) return 0;
    File f = SD.open(kParamsFile, FILE_READ);
    if (!f) return 0;
    int applied = 0;
    char line[64];
    while (f.available()) {
        const int n = f.readBytesUntil('\n', line, sizeof(line) - 1);
        line[n > 0 ? n : 0] = '\0';
        if (n <= 0 || line[0] == '#') continue;
        const SetResult r = params.apply_line(line);
        if (r == SetResult::Ok) {
            ++applied;
        } else {
            LogLine l;
            l.raw("#warn,PARAMS.TXT ").raw(to_string(r)).raw(": ").raw(line);
            report.write(l);
        }
    }
    f.close();
    return applied;
}

SdStats SdLogger::take_stats(uint32_t now_ms) {
    SdStats s;
    s.t_ms = now_ms;
    s.ok = ok_;
    s.bytes = bytes_;
    const uint32_t dt = elapsed(now_ms, last_stats_ms_);
    s.kbps = dt > 0 ? static_cast<float>(interval_bytes_) / static_cast<float>(dt) : 0.0f;  // bytes/ms == kB/s
    s.max_write_us = max_write_us_;
    s.errors = errors_;
    interval_bytes_ = 0;
    max_write_us_ = 0;
    last_stats_ms_ = now_ms;
    return s;
}

bool SdLogger::self_test(uint32_t bytes, float& write_kbps, float& read_kbps) {
    if (!mounted_) mounted_ = SD.begin(BUILTIN_SDCARD);
    if (!mounted_) return false;
    static uint8_t block[512];
    const char* name = "SDTEST.BIN";
    SD.remove(name);
    File f = SD.open(name, FILE_WRITE_BEGIN);
    if (!f) return false;
    uint32_t start = micros();
    for (uint32_t done = 0; done < bytes; done += sizeof(block)) {
        for (size_t i = 0; i < sizeof(block); ++i) block[i] = static_cast<uint8_t>((done + i) * 31u + 7u);
        if (f.write(block, sizeof(block)) != sizeof(block)) {
            f.close();
            return false;
        }
    }
    f.close();
    write_kbps = static_cast<float>(bytes) / (static_cast<float>(micros() - start) / 1000.0f);

    f = SD.open(name, FILE_READ);
    if (!f) return false;
    start = micros();
    bool match = true;
    for (uint32_t done = 0; done < bytes && match; done += sizeof(block)) {
        if (f.read(block, sizeof(block)) != static_cast<int>(sizeof(block))) match = false;
        for (size_t i = 0; i < sizeof(block) && match; ++i) {
            match = block[i] == static_cast<uint8_t>((done + i) * 31u + 7u);
        }
    }
    read_kbps = static_cast<float>(bytes) / (static_cast<float>(micros() - start) / 1000.0f);
    f.close();
    SD.remove(name);
    return match;
}

}  // namespace ap

#endif  // ARDUINO
