// Driver protocol tests: decoding, math and recovery, with fake buses.
#include <array>
#include <cstring>
#include <string>

#include "drivers/gps/gps_nmea.h"
#include "drivers/ms4525do/ms4525do.h"
#include "drivers/ms5611/ms5611.h"
#include "drivers/radio/mavlink_radio.h"
#include "drivers/servo/servo_outputs.h"
#include "fakes.h"
#include "test_framework.h"

using namespace ap;

// ---------------------------------------------------------------- MS5611
TEST(ms5611_crc_matches_an520_example) {
    // Application note AN520 example PROM; its CRC nibble is 0xB.
    CHECK(ms5611::prom_crc4({0x3132, 0x3334, 0x3536, 0x3738, 0x3940, 0x4142, 0x4344, 0x4500}) == 0xB);
}

TEST(ms5611_compensation_matches_datasheet_example) {
    // MS5611-01BA03 datasheet: C1..C6, D1, D2 -> 2007 (20.07 C), 100009 (1000.09 mbar)
    const std::array<uint16_t, 8> c = {0, 40127, 36924, 23317, 23282, 33464, 28312, 0};
    const BaroSample s = ms5611::compensate(c, 9085466, 8569150);
    CHECK_NEAR(s.temp_c, 20.07, 0.001);
    CHECK_NEAR(s.pressure_pa, 100009, 0.5);
}

TEST(ms5611_cold_uses_second_order_correction) {
    const std::array<uint16_t, 8> c = {0, 40127, 36924, 23317, 23282, 33464, 28312, 0};
    const BaroSample warm = ms5611::compensate(c, 9085466, 8569150);
    const BaroSample cold = ms5611::compensate(c, 9085466, 8000000);
    CHECK(cold.temp_c < 20.0f);
    CHECK(cold.pressure_pa != warm.pressure_pa);
}

// A fake MS5611 that answers commands like the real chip.
struct FakeMs5611 {
    std::array<uint16_t, 8> prom = {0, 40127, 36924, 23317, 23282, 33464, 28312, 0};
    uint8_t last = 0;
    uint32_t d1 = 9085466, d2 = 8569150;
    bool alive = true;
    FakeMs5611() { prom[7] = static_cast<uint16_t>(prom[7] | ms5611::prom_crc4(prom)); }
    bool handle(uint8_t addr, const uint8_t* out, size_t out_len, uint8_t* in, size_t in_len) {
        if (!alive || addr != 0x77) return false;
        if (out_len == 1) last = out[0];
        if (in_len == 2 && last >= 0xA0 && last <= 0xAE) {
            const uint16_t w = prom[(last - 0xA0) / 2];
            in[0] = static_cast<uint8_t>(w >> 8);
            in[1] = static_cast<uint8_t>(w);
        } else if (in_len == 3) {
            const uint32_t v = conversion == 1 ? d1 : d2;
            in[0] = static_cast<uint8_t>(v >> 16);
            in[1] = static_cast<uint8_t>(v >> 8);
            in[2] = static_cast<uint8_t>(v);
        }
        if (out_len == 1 && (last & 0xF0) == 0x40) conversion = 1;
        if (out_len == 1 && (last & 0xF0) == 0x50) conversion = 2;
        return true;
    }
    int conversion = 0;
};

TEST(ms5611_driver_produces_samples_and_recovers) {
    fake::I2c bus;
    FakeMs5611 chip;
    bus.handler = [&](uint8_t a, const uint8_t* o, size_t on, uint8_t* i, size_t in) { return chip.handle(a, o, on, i, in); };
    Ms5611Config config;
    Ms5611 baro(bus, config);
    baro.begin(0);
    int samples = 0;
    BaroSample s;
    for (uint32_t t = 0; t < 1000; ++t) {
        baro.poll(t);
        if (baro.take(s)) ++samples;
    }
    CHECK(samples > 50);  // ~90 Hz at OSR 4096 with temp every 5th
    CHECK_NEAR(s.pressure_pa, 100009, 0.5);
    CHECK(baro.health().ok());

    chip.alive = false;  // unplug
    for (uint32_t t = 1000; t < 1500; ++t) baro.poll(t);
    baro.update_health(1500);
    CHECK(!baro.health().ok());
    chip.alive = true;  // plug back in: driver restarts by itself
    for (uint32_t t = 1500; t < 3000; ++t) {
        baro.poll(t);
        baro.take(s);
    }
    baro.update_health(3000);
    CHECK(baro.health().ok());
}

TEST(ms5611_rejects_bad_prom_crc) {
    fake::I2c bus;
    FakeMs5611 chip;
    chip.prom[7] ^= 0x1;  // corrupt the CRC nibble
    bus.handler = [&](uint8_t a, const uint8_t* o, size_t on, uint8_t* i, size_t in) { return chip.handle(a, o, on, i, in); };
    Ms5611Config config;
    Ms5611 baro(bus, config);
    baro.begin(0);
    BaroSample s;
    bool got = false;
    for (uint32_t t = 0; t < 2000; ++t) {
        baro.poll(t);
        got = got || baro.take(s);
    }
    CHECK(!got);
    CHECK(baro.health().state() == HealthState::Fault);
}

// ---------------------------------------------------------------- MS4525DO
static void encode4525(uint16_t counts, uint16_t temp_raw, uint8_t status, uint8_t out[4]) {
    out[0] = static_cast<uint8_t>((status << 6) | ((counts >> 8) & 0x3F));
    out[1] = static_cast<uint8_t>(counts);
    out[2] = static_cast<uint8_t>(temp_raw >> 3);
    out[3] = static_cast<uint8_t>((temp_raw & 0x7) << 5);
}

TEST(ms4525_decode_type_a) {
    Ms4525Config c;  // +/-1 psi, type A
    uint8_t b[4];
    encode4525(8192, 1023, 0, b);  // mid-scale -> ~0 Pa, temp raw 1023 -> ~49.95 C
    ms4525::Raw r = ms4525::decode(b, c);
    CHECK(r.status == ms4525::Status::Normal);
    CHECK_NEAR(r.pressure_pa, 0.0, 1.0);
    CHECK_NEAR(r.temp_c, 1023 * 200.0 / 2047.0 - 50.0, 0.01);
    encode4525(static_cast<uint16_t>(0.9 * 16383), 0, 0, b);  // 90 % -> +1 psi
    CHECK_NEAR(ms4525::decode(b, c).pressure_pa, 6894.757, 2.0);
    c.reverse = 1;
    CHECK_NEAR(ms4525::decode(b, c).pressure_pa, -6894.757, 2.0);
    encode4525(8192, 0, 2, b);
    CHECK(ms4525::decode(b, c).status == ms4525::Status::Stale);
}

TEST(ms4525_airspeed_formula) {
    CHECK_NEAR(ms4525::airspeed_from_pressure(61.25f, 1.225f), 10.0, 1e-3);  // q = 1/2 rho v^2
    CHECK_NEAR(ms4525::airspeed_from_pressure(-5.0f, 1.225f), 0.0, 1e-9);
}

TEST(ms4525_zeroes_offset_at_startup) {
    fake::I2c bus;
    uint16_t counts = 8300;  // a small offset, sensor at rest
    bus.handler = [&](uint8_t, const uint8_t*, size_t, uint8_t* in, size_t n) {
        if (n == 4) encode4525(counts, 1000, 0, in);
        return true;
    };
    Ms4525Config config;
    config.zero_samples = 10;
    Ms4525do air(bus, config);
    air.begin(0);
    AirspeedSample s;
    for (uint32_t t = 0; t <= 400; ++t) {
        air.poll(t);
        air.take(s);
    }
    CHECK(air.zeroed());
    CHECK_NEAR(s.diff_pa, 0.0, 0.01);
    counts = 8400;  // now blow into the pitot
    for (uint32_t t = 401; t <= 500; ++t) {
        air.poll(t);
        air.take(s);
    }
    CHECK(s.diff_pa > 50);
    CHECK(s.airspeed_mps > 5);
    CHECK(config.zero_pa == 0.0f);  // so `save` doesn't store today's offset
    air.begin(501);                 // "restart airspeed" measures the zero again
    for (uint32_t t = 501; t <= 900; ++t) {
        air.poll(t);
        air.take(s);
    }
    CHECK_NEAR(s.diff_pa, 0.0, 0.01);
}

// ---------------------------------------------------------------- NMEA / GPS
TEST(nmea_parses_gga_and_rmc) {
    NmeaParser p;
    const char* gga = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
    const char* rmc = "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n";
    NmeaParser::Sentence last = NmeaParser::Sentence::None;
    for (const char* c = gga; *c; ++c) {
        const auto s = p.feed(*c);
        if (s != NmeaParser::Sentence::None) last = s;
    }
    CHECK(last == NmeaParser::Sentence::Gga);
    for (const char* c = rmc; *c; ++c) {
        const auto s = p.feed(*c);
        if (s != NmeaParser::Sentence::None) last = s;
    }
    CHECK(last == NmeaParser::Sentence::Rmc);
    CHECK_NEAR(p.fix().lat_deg, 48.1173, 1e-6);
    CHECK_NEAR(p.fix().lon_deg, 11.516666667, 1e-6);
    CHECK(p.fix().satellites == 8);
    CHECK_NEAR(p.fix().alt_m, 545.4, 1e-3);
    CHECK_NEAR(p.fix().speed_mps, 22.4 * 0.514444, 1e-3);
    CHECK_NEAR(p.fix().course_deg, 84.4, 1e-3);
    CHECK(p.checksum_errors() == 0);
}

TEST(nmea_rejects_bad_checksum_and_handles_south_west) {
    NmeaParser p;
    for (const char* c = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48\r\n"; *c; ++c) p.feed(*c);
    CHECK(p.checksum_errors() == 1);
    CHECK_NEAR(nmea::parse_coordinate("3345.1234", "S"), -(33 + 45.1234 / 60), 1e-9);
    CHECK_NEAR(nmea::parse_coordinate("08423.5000", "W"), -(84 + 23.5 / 60), 1e-9);
}

TEST(nmea_builds_pmtk_commands) {
    char out[64];
    NmeaParser::make_command("PMTK220,200", out, sizeof(out));
    CHECK(std::string(out) == "$PMTK220,200*2C\r\n");  // checksum from the MTK command manual
}

TEST(gps_driver_publishes_one_sample_per_epoch_and_switches_baud) {
    fake::Uart uart;
    GpsConfig config;
    config.baud_target = 57600;
    GpsNmea gps(uart, config);
    gps.begin(0);
    CHECK(uart.baud == 9600);
    const std::string sent(uart.tx.begin(), uart.tx.end());
    CHECK(sent.find("$PMTK251,57600") != std::string::npos);
    gps.poll(200);  // after the switch delay
    CHECK(uart.baud == 57600);

    uart.feed("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n");
    uart.feed("$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n");
    gps.poll(300);
    GpsSample s;
    CHECK(gps.take(s));
    CHECK(s.fix == 1 && s.satellites == 8);
    CHECK_NEAR(s.lat_deg, 48.1173, 1e-6);
    gps.poll(310);
    CHECK(!gps.take(s));  // no new epoch
}

TEST(gps_without_satellites_still_publishes) {
    // No sky view: RMC arrives with an empty time field. Every one is a sample.
    fake::Uart uart;
    GpsConfig config;
    GpsNmea gps(uart, config);
    gps.begin(0);
    for (uint32_t t : {100u, 300u}) {
        uart.feed("$GNRMC,,V,,,,,,,,,,N*4D\r\n");
        gps.poll(t);
        GpsSample s;
        CHECK(gps.take(s));
        CHECK(s.fix == 0);
    }
}

TEST(gps_driver_falls_back_to_default_baud_when_silent) {
    fake::Uart uart;
    GpsConfig config;
    config.baud_target = 57600;
    GpsNmea gps(uart, config);
    gps.begin(0);
    gps.poll(200);
    CHECK(uart.baud == 57600);
    gps.poll(3500);  // nothing for > 3 s
    CHECK(uart.baud == 9600);
}

// ---------------------------------------------------------------- MAVLink radio
static void feed_message(fake::Uart& uart, const mavlink_message_t& msg) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t n = mavlink_msg_to_send_buffer(buf, &msg);
    uart.feed(buf, n);
}

TEST(radio_decodes_rc_override_and_rejects_ignore_values) {
    fake::Uart uart;
    RadioConfig config;
    MavlinkRadio radio(uart, config);
    radio.begin(0);
    mavlink_message_t msg;
    mavlink_msg_rc_channels_override_pack(255, 0, &msg, 1, 1, 1500, 1600, 1100, 1400, 1900, 1000, 0, 65535, 0, 0, 0,
                                          0, 0, 0, 0, 0, 0, 0);
    feed_message(uart, msg);
    radio.poll(10);
    RcSample rc;
    CHECK(radio.take(rc));
    CHECK(rc.ch[1] == 1600 && rc.ch[4] == 1900);
    CHECK(rc.ch[6] == 1000);  // "ignore" value keeps the previous/default
    CHECK(radio.last_rc_ms() == 10);

    mavlink_msg_rc_channels_override_pack(255, 0, &msg, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    feed_message(uart, msg);
    radio.poll(20);
    CHECK(!radio.take(rc));  // all zero = no real sticks
}

TEST(radio_send_drops_instead_of_blocking) {
    fake::Uart uart;
    RadioConfig config;
    MavlinkRadio radio(uart, config);
    mavlink_message_t msg;
    mavlink_msg_heartbeat_pack(1, 1, &msg, MAV_TYPE_FIXED_WING, MAV_AUTOPILOT_GENERIC, 0, 0, 0);
    CHECK(radio.send(msg));
    uart.space = 3;
    CHECK(!radio.send(msg));
    CHECK(radio.stats(0).tx_drops == 1);
}

// ---------------------------------------------------------------- servo math
TEST(servo_duty_math) {
    CHECK(servo::pulse_to_duty(1500, 50, 15) == 2457);  // 1.5 ms of 20 ms = 7.5 % of 32768
    CHECK(servo::pulse_to_duty(1000, 400, 15) == 13107);
    CHECK(servo::pulse_to_duty(2500, 400, 15) == 32767);  // clamped below full scale
}

TEST(gps_restart_preserves_module_baud) {
    fake::Uart uart;
    GpsConfig config;
    config.baud_target = 57600;
    GpsNmea gps(uart, config);
    gps.begin(0);
    gps.poll(200);
    CHECK(uart.baud == 57600);
    uart.tx.clear();
    config.baud_target = 9600;
    gps.begin(300);
    CHECK(uart.baud == 57600);  // command must reach the module at its current baud
    const std::string sent(uart.tx.begin(), uart.tx.end());
    CHECK(sent.find("$PMTK251,9600") != std::string::npos);
    gps.poll(500);
    CHECK(uart.baud == 9600);
}
