#include "drivers/ms5611/ms5611.h"

namespace ap {

namespace {
constexpr uint8_t kReset = 0x1E;
constexpr uint8_t kReadAdc = 0x00;
constexpr uint8_t kReadProm = 0xA0;   // + 2 * word index
constexpr uint8_t kConvertD1 = 0x40;  // pressure, + OSR offset
constexpr uint8_t kConvertD2 = 0x50;  // temperature, + OSR offset
constexpr uint32_t kResetWaitMs = 3;
constexpr uint32_t kRetryMs = 500;
}  // namespace

namespace ms5611 {

uint8_t prom_crc4(std::array<uint16_t, 8> prom) {
    // AN520: CRC-4 over the 16 PROM bytes, with the CRC nibble itself zeroed.
    uint16_t remainder = 0;
    prom[7] &= 0xFF00;
    for (int i = 0; i < 16; ++i) {
        remainder ^= (i % 2 == 1) ? (prom[i / 2] & 0x00FF) : (prom[i / 2] >> 8);
        for (int bit = 0; bit < 8; ++bit) {
            remainder = (remainder & 0x8000) ? static_cast<uint16_t>((remainder << 1) ^ 0x3000)
                                             : static_cast<uint16_t>(remainder << 1);
        }
    }
    return static_cast<uint8_t>((remainder >> 12) & 0x0F);
}

BaroSample compensate(const std::array<uint16_t, 8>& c, uint32_t d1, uint32_t d2) {
    // Datasheet section "Pressure and temperature calculation", with the
    // second-order correction for temperatures below 20 C.
    const int64_t dt = static_cast<int64_t>(d2) - static_cast<int64_t>(c[5]) * 256;
    int64_t temp = 2000 + dt * c[6] / 8388608;
    int64_t off = static_cast<int64_t>(c[2]) * 65536 + static_cast<int64_t>(c[4]) * dt / 128;
    int64_t sens = static_cast<int64_t>(c[1]) * 32768 + static_cast<int64_t>(c[3]) * dt / 256;
    if (temp < 2000) {
        const int64_t t2 = dt * dt / 2147483648LL;
        const int64_t low = (temp - 2000) * (temp - 2000);
        int64_t off2 = 5 * low / 2;
        int64_t sens2 = 5 * low / 4;
        if (temp < -1500) {
            const int64_t very_low = (temp + 1500) * (temp + 1500);
            off2 += 7 * very_low;
            sens2 += 11 * very_low / 2;
        }
        temp -= t2;
        off -= off2;
        sens -= sens2;
    }
    BaroSample s;
    s.pressure_pa = static_cast<float>((static_cast<int64_t>(d1) * sens / 2097152 - off) / 32768);
    s.temp_c = static_cast<float>(temp) / 100.0f;
    return s;
}

bool osr_settings(int32_t osr, uint8_t& command_offset, uint32_t& wait_ms) {
    switch (osr) {  // datasheet max conversion times, rounded up
        case 256: command_offset = 0; wait_ms = 1; return true;
        case 512: command_offset = 2; wait_ms = 2; return true;
        case 1024: command_offset = 4; wait_ms = 3; return true;
        case 2048: command_offset = 6; wait_ms = 5; return true;
        case 4096: command_offset = 8; wait_ms = 10; return true;
        default: return false;
    }
}

}  // namespace ms5611

void Ms5611::register_params(ParamRegistry& params) {
    params.add_int("baro.osr", &config_.osr, 256, 4096, "oversampling 256..4096", kParamRestartDevice);
    params.add_int("baro.temp_every", &config_.temp_every, 1, 100, "pressure samples per temperature");
}

void Ms5611::begin(uint32_t now_ms) {
    if (!ms5611::osr_settings(config_.osr, osr_offset_, conversion_ms_)) {
        config_.osr = 4096;
        ms5611::osr_settings(config_.osr, osr_offset_, conversion_ms_);
    }
    health_.starting(now_ms);
    step_ = Step::Reset;
    next_ms_ = now_ms;
}

void Ms5611::fail(uint32_t now_ms) {
    if (health_.error(now_ms)) {
        step_ = Step::Reset;  // too many errors in a row: start over
        wait(now_ms, kRetryMs);
    } else {
        step_ = Step::StartTemperature;  // single glitch: just redo the conversion
        wait(now_ms, 1);
    }
}

bool Ms5611::read_adc(uint32_t& value) {
    uint8_t raw[3];
    if (!bus_.write_read(static_cast<uint8_t>(config_.address), &kReadAdc, 1, raw, 3)) return false;
    value = (static_cast<uint32_t>(raw[0]) << 16) | (static_cast<uint32_t>(raw[1]) << 8) | raw[2];
    return value != 0;  // 0 means the conversion was not finished
}

void Ms5611::poll(uint32_t now_ms) {
    if (!time_reached(now_ms, next_ms_)) return;

    switch (step_) {
        case Step::Reset:
            if (!command(kReset)) {
                health_.fault(now_ms);
                wait(now_ms, kRetryMs);
                return;
            }
            step_ = Step::ReadProm;
            wait(now_ms, kResetWaitMs);
            return;

        case Step::ReadProm: {
            for (uint8_t i = 0; i < 8; ++i) {
                const uint8_t cmd = static_cast<uint8_t>(kReadProm + 2 * i);
                uint8_t raw[2];
                if (!bus_.write_read(static_cast<uint8_t>(config_.address), &cmd, 1, raw, 2)) {
                    health_.fault(now_ms);
                    step_ = Step::Reset;
                    wait(now_ms, kRetryMs);
                    return;
                }
                prom_[i] = static_cast<uint16_t>((raw[0] << 8) | raw[1]);
            }
            const bool blank = prom_[1] == 0 || prom_[1] == 0xFFFF;
            if (blank || ms5611::prom_crc4(prom_) != (prom_[7] & 0x0F)) {
                health_.fault(now_ms);  // wrong chip, bad wiring or corrupted PROM
                step_ = Step::Reset;
                wait(now_ms, kRetryMs);
                return;
            }
            step_ = Step::StartTemperature;
            return;
        }

        case Step::StartTemperature:
            if (!command(kConvertD2 + osr_offset_)) return fail(now_ms);
            step_ = Step::ReadTemperature;
            wait(now_ms, conversion_ms_);
            return;

        case Step::ReadTemperature:
            if (!read_adc(d2_)) return fail(now_ms);
            pressure_count_ = 0;
            step_ = Step::StartPressure;
            return;

        case Step::StartPressure:
            if (!command(kConvertD1 + osr_offset_)) return fail(now_ms);
            step_ = Step::ReadPressure;
            wait(now_ms, conversion_ms_);
            return;

        case Step::ReadPressure: {
            uint32_t d1 = 0;
            if (!read_adc(d1)) return fail(now_ms);
            BaroSample s = ms5611::compensate(prom_, d1, d2_);
            s.t_ms = now_ms;
            publish(s);
            ++pressure_count_;
            step_ = (pressure_count_ >= config_.temp_every) ? Step::StartTemperature : Step::StartPressure;
            return;
        }
    }
}

}  // namespace ap
