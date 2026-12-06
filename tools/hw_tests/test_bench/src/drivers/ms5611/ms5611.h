// MS5611 barometer (GY-63 board), I2C.
//
// Non-blocking: each conversion is started on one poll() and read on a later
// one, so the sensors task never sleeps inside the driver.
//   reset -> read PROM (check CRC) -> [temperature] -> pressure -> publish -> ...
// Temperature is re-measured every `temp_every` pressure samples.
#pragma once

#include <array>
#include <cstdint>

#include "drivers/device.h"
#include "drivers/i2c_bus.h"
#include "messages/samples.h"

namespace ap {

struct Ms5611Config {
    int32_t address = 0x77;    // 0x77 with CSB low (GY-63 default), 0x76 with CSB high
    int32_t osr = 4096;        // 256, 512, 1024, 2048 or 4096
    int32_t temp_every = 5;    // pressure samples per temperature sample
};

namespace ms5611 {
// Pure math, exposed for unit tests (values from the datasheet example).
uint8_t prom_crc4(std::array<uint16_t, 8> prom);
BaroSample compensate(const std::array<uint16_t, 8>& c, uint32_t d1, uint32_t d2);
// Conversion command offset and wait time for an oversampling ratio.
bool osr_settings(int32_t osr, uint8_t& command_offset, uint32_t& wait_ms);
}  // namespace ms5611

class Ms5611 : public Sensor<BaroSample> {
public:
    Ms5611(I2cBus& bus, Ms5611Config& config) : Sensor("baro"), bus_(bus), config_(config) {}

    void begin(uint32_t now_ms) override;
    void poll(uint32_t now_ms) override;
    void register_params(ParamRegistry& params) override;
    uint32_t stale_after_ms() const override { return 200; }

private:
    enum class Step : uint8_t { Reset, ReadProm, StartTemperature, ReadTemperature, StartPressure, ReadPressure };

    bool command(uint8_t c) { return bus_.write_byte(static_cast<uint8_t>(config_.address), c); }
    bool read_adc(uint32_t& value);
    void fail(uint32_t now_ms);
    void wait(uint32_t now_ms, uint32_t ms) { next_ms_ = now_ms + ms; }

    I2cBus& bus_;
    Ms5611Config& config_;
    Step step_ = Step::Reset;
    uint32_t next_ms_ = 0;
    std::array<uint16_t, 8> prom_{};
    uint32_t d2_ = 0;
    int32_t pressure_count_ = 0;
    uint8_t osr_offset_ = 8;
    uint32_t conversion_ms_ = 10;
};

}  // namespace ap
