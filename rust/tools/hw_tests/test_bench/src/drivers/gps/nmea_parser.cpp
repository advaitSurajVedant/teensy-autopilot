#include "drivers/gps/nmea_parser.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace ap {

namespace {
constexpr float kMpsPerKnot = 0.514444f;

int hex_value(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}
}  // namespace

namespace nmea {

double parse_coordinate(const char* value, const char* hemisphere) {
    if (value == nullptr || *value == '\0') return 0.0;
    const double raw = strtod(value, nullptr);  // ddmm.mmmm or dddmm.mmmm
    const double degrees = static_cast<int>(raw / 100.0);
    double result = degrees + (raw - degrees * 100.0) / 60.0;
    if (hemisphere != nullptr && (*hemisphere == 'S' || *hemisphere == 'W')) result = -result;
    return result;
}

uint32_t parse_time(const char* value) {
    if (value == nullptr || *value == '\0') return 0;
    const double t = strtod(value, nullptr);
    return static_cast<uint32_t>(t * 1000.0 + 0.5);
}

}  // namespace nmea

void NmeaParser::recent(char* out, size_t size) const {
    size_t n = 0;
    const size_t have = bytes_ < kRecent ? bytes_ : kRecent;
    for (size_t i = 0; i < have && n + 1 < size; ++i) {
        out[n++] = recent_[(bytes_ - have + i) % kRecent];
    }
    if (size > 0) out[n] = '\0';
}

NmeaParser::Sentence NmeaParser::feed(char c) {
    // Printable only, and no commas (they would split the log line).
    recent_[bytes_ % kRecent] = (c >= 32 && c < 127 && c != ',') ? c : (c == ',' ? ';' : '?');
    ++bytes_;
    if (c == '$') {
        in_sentence_ = true;
        len_ = 0;
        return Sentence::None;
    }
    if (!in_sentence_) return Sentence::None;
    if (c == '\r' || c == '\n') {
        in_sentence_ = false;
        buf_[len_] = '\0';
        return finish();
    }
    if (len_ >= kMax) {  // garbage or a sentence we don't care about
        in_sentence_ = false;
        return Sentence::None;
    }
    buf_[len_++] = c;
    return Sentence::None;
}

NmeaParser::Sentence NmeaParser::finish() {
    // buf_ holds everything between '$' and the line end, e.g. "GPGGA,...*5B".
    char* star = strchr(buf_, '*');
    if (star == nullptr || star[1] == '\0' || star[2] == '\0') {
        ++checksum_errors_;
        return Sentence::None;
    }
    uint8_t sum = 0;
    for (char* p = buf_; p < star; ++p) sum ^= static_cast<uint8_t>(*p);
    const int hi = hex_value(star[1]);
    const int lo = hex_value(star[2]);
    if (hi < 0 || lo < 0 || sum != ((hi << 4) | lo)) {
        ++checksum_errors_;
        return Sentence::None;
    }
    *star = '\0';
    ++sentences_;

    // Split into fields in place. Empty fields stay as "".
    char* fields[24];
    int n = 0;
    char* p = buf_;
    fields[n++] = p;
    while (*p && n < 24) {
        if (*p == ',') {
            *p = '\0';
            fields[n++] = p + 1;
        }
        ++p;
    }
    // The talker ID (GP, GN, GL, ...) is ignored; only the sentence type matters.
    const char* type = fields[0];
    if (strlen(type) != 5) return Sentence::Other;
    if (strcmp(type + 2, "GGA") == 0) return parse_gga(fields, n) ? Sentence::Gga : Sentence::Other;
    if (strcmp(type + 2, "RMC") == 0) return parse_rmc(fields, n) ? Sentence::Rmc : Sentence::Other;
    return Sentence::Other;
}

bool NmeaParser::parse_gga(char** f, int n) {
    if (n < 10) return false;
    fix_.gga_time = nmea::parse_time(f[1]);
    fix_.quality = static_cast<uint8_t>(atoi(f[6]));
    fix_.satellites = static_cast<uint8_t>(atoi(f[7]));
    fix_.hdop = *f[8] ? strtof(f[8], nullptr) : 99.0f;
    if (fix_.quality > 0) {
        fix_.lat_deg = nmea::parse_coordinate(f[2], f[3]);
        fix_.lon_deg = nmea::parse_coordinate(f[4], f[5]);
        fix_.alt_m = strtof(f[9], nullptr);
    }
    return true;
}

bool NmeaParser::parse_rmc(char** f, int n) {
    if (n < 10) return false;
    fix_.rmc_time = nmea::parse_time(f[1]);
    fix_.rmc_valid = f[2][0] == 'A';
    if (fix_.rmc_valid) {
        fix_.lat_deg = nmea::parse_coordinate(f[3], f[4]);
        fix_.lon_deg = nmea::parse_coordinate(f[5], f[6]);
        fix_.speed_mps = strtof(f[7], nullptr) * kMpsPerKnot;
        fix_.course_deg = strtof(f[8], nullptr);
    }
    return true;
}

size_t NmeaParser::make_command(const char* body, char* out, size_t size) {
    uint8_t sum = 0;
    for (const char* p = body; *p; ++p) sum ^= static_cast<uint8_t>(*p);
    const int n = snprintf(out, size, "$%s*%02X\r\n", body, sum);
    return (n < 0 || static_cast<size_t>(n) >= size) ? 0 : static_cast<size_t>(n);
}

}  // namespace ap
