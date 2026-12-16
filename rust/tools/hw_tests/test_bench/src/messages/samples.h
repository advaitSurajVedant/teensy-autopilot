// Plain data produced by drivers. Each sample knows how to log itself.
//
// To add a field: add it to the struct, to kFields and to log(). The host tools
// read kFields from the "#schema" line, so nothing else needs to change.
#pragma once

#include <cstdint>

#include "core/log_line.h"

namespace ap {

struct ImuSample {  // BNO085
    static constexpr const char* kStream = "imu";
    static constexpr const char* kFields = "qw,qx,qy,qz,gx_rps,gy_rps,gz_rps,accuracy";
    uint32_t t_ms = 0;
    float qw = 1, qx = 0, qy = 0, qz = 0;  // body->earth rotation, unit quaternion
    float gx = 0, gy = 0, gz = 0;          // calibrated body rates, rad/s
    uint8_t accuracy = 0;                  // BNO085 status bits 0..3 (3 = best)
    void log(LogLine& l) const {
        l.start(kStream, t_ms).f(qw, 5).f(qx, 5).f(qy, 5).f(qz, 5).f(gx, 4).f(gy, 4).f(gz, 4).u(accuracy);
    }
};

struct BaroSample {  // MS5611
    static constexpr const char* kStream = "baro";
    static constexpr const char* kFields = "pressure_pa,temp_c";
    uint32_t t_ms = 0;
    float pressure_pa = 0;
    float temp_c = 0;
    void log(LogLine& l) const { l.start(kStream, t_ms).f(pressure_pa, 1).f(temp_c, 2); }
};

struct AirspeedSample {  // MS4525DO
    static constexpr const char* kStream = "airspeed";
    static constexpr const char* kFields = "diff_pa,temp_c,airspeed_mps";
    uint32_t t_ms = 0;
    float diff_pa = 0;       // after zero offset
    float temp_c = 0;
    float airspeed_mps = 0;  // indicated airspeed
    void log(LogLine& l) const { l.start(kStream, t_ms).f(diff_pa, 2).f(temp_c, 2).f(airspeed_mps, 2); }
};

struct RangeSample {  // VL53L1X
    static constexpr const char* kStream = "range";
    static constexpr const char* kFields = "distance_mm,status";
    uint32_t t_ms = 0;
    uint16_t distance_mm = 0;
    uint8_t status = 0;  // 0 = valid; other values are the sensor's range status
    void log(LogLine& l) const { l.start(kStream, t_ms).u(distance_mm).u(status); }
};

struct GpsSample {  // PA1010D (NMEA)
    static constexpr const char* kStream = "gps";
    static constexpr const char* kFields = "fix,sats,lat_deg,lon_deg,alt_m,speed_mps,course_deg,hdop";
    uint32_t t_ms = 0;
    uint8_t fix = 0;  // 0 none, 1 GPS, 2 DGPS
    uint8_t satellites = 0;
    double lat_deg = 0, lon_deg = 0;
    float alt_m = 0;       // above mean sea level
    float speed_mps = 0;   // ground speed
    float course_deg = 0;  // over ground
    float hdop = 99;
    void log(LogLine& l) const {
        l.start(kStream, t_ms).u(fix).u(satellites).d(lat_deg, 7).d(lon_deg, 7).f(alt_m, 1)
            .f(speed_mps, 2).f(course_deg, 1).f(hdop, 2);
    }
};

struct RcSample {  // RC_CHANNELS_OVERRIDE over the ELRS MAVLink link
    static constexpr int kChannels = 8;
    static constexpr const char* kStream = "rc";
    static constexpr const char* kFields = "ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8";
    uint32_t t_ms = 0;
    uint16_t ch[kChannels] = {1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000};  // microseconds
    void log(LogLine& l) const {
        l.start(kStream, t_ms);
        for (uint16_t c : ch) l.u(c);
    }
};

struct RadioStats {  // link counters, published by the radio task
    static constexpr const char* kStream = "radio";
    static constexpr const char* kFields = "rx_msgs,rx_drops,tx_msgs,tx_drops,rssi,remrssi,gcs_seen";
    uint32_t t_ms = 0;
    uint32_t rx_msgs = 0, rx_drops = 0, tx_msgs = 0, tx_drops = 0;
    uint8_t rssi = 0, remrssi = 0;  // from RADIO_STATUS, 0..254 (255 = unknown)
    uint8_t gcs_seen = 0;           // 1 if a ground station heartbeat was seen recently
    void log(LogLine& l) const {
        l.start(kStream, t_ms).u(rx_msgs).u(rx_drops).u(tx_msgs).u(tx_drops).u(rssi).u(remrssi).u(gcs_seen);
    }
};

}  // namespace ap
