// MS4525DO differential pressure (airspeed) sensor, I2C.
//
// The sensor updates internally; reading 4 bytes returns the latest result and
// a status flag saying whether it is new. At startup the first `zero_samples`
// readings are averaged to find the zero offset (keep the pitot still and covered
// from wind while powering up), unless air.zero_pa is set to a non-zero value.
// "restart airspeed" measures it again.
#pragma once

#include <cstdint>

#include "core/time.h"
#include "drivers/device.h"
#include "drivers/i2c_bus.h"
#include "messages/samples.h"

namespace ap {

struct Ms4525Config {
    int32_t address = 0x28;
    float range_psi = 1.0f;     // +/- full scale; the 4525DO-DS5AI001DP is +/-1 psi
    int32_t output_type = 0;    // 0 = type A (10..90 %), 1 = type B (5..95 %)
    int32_t period_ms = 20;     // read interval
    int32_t zero_samples = 50;  // averaged at startup to find the offset
    float zero_pa = 0.0f;       // offset; 0 = measure at startup
    int32_t reverse = 0;        // 1 if the pitot/static tubes are swapped
    float air_density = 1.225f; // sea-level ISA, gives indicated airspeed
};

namespace ms4525 {
enum class Status : uint8_t { Normal = 0, Reserved = 1, Stale = 2, Fault = 3 };
struct Raw {
    Status status;
    float pressure_pa;  // before zero offset
    float temp_c;
};
// Decodes the 4-byte response. Pure function for unit tests.
Raw decode(const uint8_t bytes[4], const Ms4525Config& config);
float airspeed_from_pressure(float diff_pa, float density);
}  // namespace ms4525

class Ms4525do : public Sensor<AirspeedSample> {
public:
    Ms4525do(I2cBus& bus, Ms4525Config& config) : Sensor("airspeed"), bus_(bus), config_(config) {}

    void begin(uint32_t now_ms) override;
    void poll(uint32_t now_ms) override;
    void register_params(ParamRegistry& params) override;
    uint32_t stale_after_ms() const override { return 200; }

    bool zeroed() const { return zero_count_ >= config_.zero_samples || config_.zero_pa != 0.0f; }

private:
    I2cBus& bus_;
    Ms4525Config& config_;
    Periodic timer_;
    int32_t zero_count_ = 0;
    double zero_sum_ = 0;
    float measured_zero_pa_ = 0;
};

}  // namespace ap
