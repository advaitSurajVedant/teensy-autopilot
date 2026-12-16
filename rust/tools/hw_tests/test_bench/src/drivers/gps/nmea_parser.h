// Small NMEA 0183 parser for the two sentences we need: GGA and RMC.
// Feed it one byte at a time; it reports when a checked sentence was decoded.
#pragma once

#include <cstddef>
#include <cstdint>

namespace ap {

struct NmeaFix {
    // From GGA
    uint32_t gga_time = 0;  // hhmmss * 1000 + milliseconds, as received
    uint8_t quality = 0;    // 0 invalid, 1 GPS, 2 DGPS
    uint8_t satellites = 0;
    float hdop = 99.0f;
    float alt_m = 0.0f;
    // From RMC
    uint32_t rmc_time = 0;
    bool rmc_valid = false;  // status 'A'
    float speed_mps = 0.0f;
    float course_deg = 0.0f;
    // From either
    double lat_deg = 0.0;
    double lon_deg = 0.0;
};

class NmeaParser {
public:
    enum class Sentence : uint8_t { None, Gga, Rmc, Other };

    // Returns the sentence type when a complete, checksum-valid sentence ends.
    Sentence feed(char c);

    const NmeaFix& fix() const { return fix_; }
    uint32_t checksum_errors() const { return checksum_errors_; }
    uint32_t sentences() const { return sentences_; }
    uint32_t bytes() const { return bytes_; }  // everything received, valid or not
    // The last kRecent bytes received, non-printable ones as '?', oldest first.
    // Lets the bench show what the wire carries when nothing parses (wrong baud).
    void recent(char* out, size_t size) const;

    // "$PMTK...*hh\r\n" with the checksum filled in. Returns length or 0.
    static size_t make_command(const char* body, char* out, size_t size);

private:
    Sentence finish();
    bool parse_gga(char** f, int n);
    bool parse_rmc(char** f, int n);

    static constexpr size_t kMax = 100;
    char buf_[kMax + 1] = {};
    size_t len_ = 0;
    bool in_sentence_ = false;
    NmeaFix fix_;
    uint32_t checksum_errors_ = 0;
    uint32_t sentences_ = 0;
    uint32_t bytes_ = 0;
    static constexpr size_t kRecent = 60;
    char recent_[kRecent] = {};
};

namespace nmea {
double parse_coordinate(const char* value, const char* hemisphere);  // ddmm.mmmm -> degrees
uint32_t parse_time(const char* value);                              // hhmmss.sss -> hhmmss*1000+ms
}  // namespace nmea

}  // namespace ap
