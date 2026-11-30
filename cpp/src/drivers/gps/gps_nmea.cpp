#include "drivers/gps/gps_nmea.h"

#include <cstdio>

#include "core/time.h"

namespace ap {

namespace {
constexpr uint32_t kSilenceTimeoutMs = 3000;
constexpr uint32_t kBaudSwitchDelayMs = 100;
}  // namespace

void GpsNmea::register_params(ParamRegistry& params) {
    params.add_int("gps.baud", &config_.baud_target, 9600, 115200, "UART baud to run at", kParamRestartDevice);
    params.add_int("gps.rate_hz", &config_.rate_hz, 1, 10, "fixes per second", kParamRestartDevice);
}

void GpsNmea::send(const char* body) {
    char line[64];
    const size_t n = NmeaParser::make_command(body, line, sizeof(line));
    if (n > 0) uart_.write(reinterpret_cast<const uint8_t*>(line), n);
}

void GpsNmea::configure_module(uint32_t now_ms) {
    // Only RMC and GGA: GLL,RMC,VTG,GGA,GSA,GSV,... (one slot per sentence type)
    send("PMTK314,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0");
    char body[32];
    const int32_t rate = config_.rate_hz < 1 ? 1 : (config_.rate_hz > 10 ? 10 : config_.rate_hz);
    snprintf(body, sizeof(body), "PMTK220,%ld", static_cast<long>(1000 / rate));
    send(body);
    if (static_cast<uint32_t>(config_.baud_target) != baud_) {
        snprintf(body, sizeof(body), "PMTK251,%ld", static_cast<long>(config_.baud_target));
        send(body);
        switch_pending_ = true;
        switch_at_ms_ = now_ms + kBaudSwitchDelayMs;  // let the command leave the UART first
    }
}

void GpsNmea::begin(uint32_t now_ms) {
    health_.starting(now_ms);
    // Restart commands must use the baud the module is currently listening on.
    if (!started_) baud_ = static_cast<uint32_t>(config_.baud_default);
    started_ = true;
    uart_.begin(baud_);
    last_sentence_ms_ = now_ms;
    switch_pending_ = false;
    configure_module(now_ms);
}

void GpsNmea::poll(uint32_t now_ms) {
    if (switch_pending_ && time_reached(now_ms, switch_at_ms_)) {
        switch_pending_ = false;
        baud_ = static_cast<uint32_t>(config_.baud_target);
        uart_.begin(baud_);
        configure_module(now_ms);  // repeat rate/sentence setup at the new baud
        last_sentence_ms_ = now_ms;
    }

    for (int n = 0; n < config_.max_bytes_per_poll && uart_.available() > 0; ++n) {
        const int c = uart_.read();
        if (c < 0) break;
        const NmeaParser::Sentence s = parser_.feed(static_cast<char>(c));
        if (s == NmeaParser::Sentence::None) continue;
        last_sentence_ms_ = now_ms;
        if (s != NmeaParser::Sentence::Rmc) continue;

        // One sample per fix epoch, on RMC (MediaTek sends GGA first, then RMC).
        const NmeaFix& f = parser_.fix();
        // Without satellites some modules send RMC with an empty time field (0):
        // publish every one then, so the rate still shows the module is alive.
        if (f.rmc_time != 0 && f.rmc_time == last_published_time_) continue;
        last_published_time_ = f.rmc_time;
        GpsSample sample;
        sample.t_ms = now_ms;
        const bool gga_same_epoch = f.gga_time == f.rmc_time;
        sample.fix = (f.rmc_valid && gga_same_epoch) ? f.quality : (f.rmc_valid ? 1 : 0);
        sample.satellites = gga_same_epoch ? f.satellites : 0;
        sample.lat_deg = f.lat_deg;
        sample.lon_deg = f.lon_deg;
        sample.alt_m = f.alt_m;
        sample.speed_mps = f.speed_mps;
        sample.course_deg = f.course_deg;
        sample.hdop = gga_same_epoch ? f.hdop : 99.0f;
        publish(sample);  // the device works even without a fix; `fix` says if it's usable
    }

    // Nothing understandable for a while: wrong baud or module reset. Try the other baud.
    if (elapsed(now_ms, last_sentence_ms_) > kSilenceTimeoutMs) {
        health_.error(now_ms, 1);
        baud_ = (baud_ == static_cast<uint32_t>(config_.baud_default)) ? static_cast<uint32_t>(config_.baud_target)
                                                                       : static_cast<uint32_t>(config_.baud_default);
        uart_.begin(baud_);
        switch_pending_ = false;
        configure_module(now_ms);
        last_sentence_ms_ = now_ms;
    }
}

}  // namespace ap
