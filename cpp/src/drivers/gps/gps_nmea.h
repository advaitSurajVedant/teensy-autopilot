// Adafruit Mini GPS (PA1010D, MediaTek) on a UART, NMEA output.
//
// On begin() the module is told to send only RMC + GGA at `rate_hz`. If
// baud_target differs from the module's power-on baud (9600), the driver asks
// the module to switch and follows it. If no valid sentence arrives for 3 s the
// driver alternates between the two bauds and re-sends the setup, so unplugging
// or power-cycling the GPS recovers by itself.
#pragma once

#include <cstdint>

#include "drivers/byte_stream.h"
#include "drivers/device.h"
#include "drivers/gps/nmea_parser.h"
#include "messages/samples.h"

namespace ap {

struct GpsConfig {
    int32_t baud_default = 9600;  // module baud after power-up
    int32_t baud_target = 9600;   // baud we run at (38400/57600 allow 10 Hz)
    int32_t rate_hz = 5;          // 1..10 fixes per second
    int32_t max_bytes_per_poll = 256;
};

class GpsNmea : public Sensor<GpsSample> {
public:
    GpsNmea(ByteStream& uart, GpsConfig& config) : Sensor("gps"), uart_(uart), config_(config) {}

    void begin(uint32_t now_ms) override;
    void poll(uint32_t now_ms) override;
    void register_params(ParamRegistry& params) override;
    uint32_t stale_after_ms() const override { return 2000; }

    const NmeaParser& parser() const { return parser_; }
    uint32_t current_baud() const { return baud_; }

private:
    void configure_module(uint32_t now_ms);
    void send(const char* body);

    ByteStream& uart_;
    GpsConfig& config_;
    NmeaParser parser_;
    uint32_t baud_ = 9600;
    uint32_t last_sentence_ms_ = 0;
    uint32_t switch_at_ms_ = 0;  // when to move our UART to the target baud
    bool switch_pending_ = false;
    bool started_ = false;
    uint32_t last_published_time_ = 0xFFFFFFFF;
};

}  // namespace ap
