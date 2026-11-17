// Host simulation of bench_baro: the real console, MS5611 driver and health
// reporter, talking to a simulated chip, exposed on a pseudo-terminal. Lets you
// run tools/bench.py end to end without hardware (Linux/macOS):
//
//   python tools/host_tests.py --sim            # builds .cache/sim_bench_baro
//   .cache/sim_bench_baro &                      # prints the pty path
//   python tools/bench.py run baro --no-upload --auto --port /dev/pts/N
#include <fcntl.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdio>
#include <random>

#include "drivers/ms5611/ms5611.h"
#include "fakes.h"
#include "services/console.h"
#include "services/health_report.h"

using namespace ap;

namespace {
int g_fd = -1;

class PtyLog : public LogOutput {
public:
    using LogOutput::write;
    void write(const char* t, size_t n) override {
        if (::write(g_fd, t, n) < 0) {
        }
    }
};

uint32_t millis_now() {
    static const auto start = std::chrono::steady_clock::now();
    return static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count());
}

// Simulated MS5611: noise shrinks with oversampling like the real part.
struct Chip {
    std::array<uint16_t, 8> prom = {0, 40127, 36924, 23317, 23282, 33464, 28312, 0};
    uint8_t last = 0;
    int conversion = 0;
    int osr = 4096;
    std::mt19937 rng{42};
    Chip() { prom[7] = static_cast<uint16_t>(prom[7] | ms5611::prom_crc4(prom)); }
    bool handle(const uint8_t* out, size_t out_len, uint8_t* in, size_t in_len) {
        if (out_len == 1) {
            last = out[0];
            if ((last & 0xF0) == 0x40 || (last & 0xF0) == 0x50) {
                conversion = (last & 0xF0) == 0x40 ? 1 : 2;
                osr = 256 << ((last & 0x0F) / 2);
            }
        }
        if (in_len == 2) {
            const uint16_t w = prom[(last - 0xA0) / 2];
            in[0] = static_cast<uint8_t>(w >> 8);
            in[1] = static_cast<uint8_t>(w);
        } else if (in_len == 3) {
            std::normal_distribution<double> noise(0.0, 40.0 * 4096.0 / osr / 8.0);
            const uint32_t v = conversion == 1 ? static_cast<uint32_t>(9085466 + noise(rng)) : 8569150u;
            in[0] = static_cast<uint8_t>(v >> 16);
            in[1] = static_cast<uint8_t>(v >> 8);
            in[2] = static_cast<uint8_t>(v);
        }
        return true;
    }
};
}  // namespace

int main() {
    int slave = -1;
    char name[128];
    termios raw{};
    cfmakeraw(&raw);  // no echo: otherwise the pty would feed our own output back to us
    if (openpty(&g_fd, &slave, name, &raw, nullptr) != 0) return 1;
    std::printf("%s\n", name);
    std::fflush(stdout);
    fcntl(g_fd, F_SETFL, O_NONBLOCK);

    fake::I2c bus;
    Chip chip;
    bus.handler = [&](uint8_t, const uint8_t* o, size_t on, uint8_t* i, size_t in) { return chip.handle(o, on, i, in); };
    Ms5611Config config;
    Ms5611 baro(bus, config);
    ParamRegistry params;
    baro.register_params(params);
    Device* devices[] = {&baro};
    Console console({"bench_baro", "cpp-sim", "host"}, params, devices, 1);
    PtyLog log;
    HealthReporter health;
    Periodic health_timer(1000);
    baro.begin(millis_now());
    for (;;) {
        const uint32_t now = millis_now();
        char c;
        while (read(g_fd, &c, 1) == 1) console.feed(c, now, log);
        if (baro.take_restart_request()) baro.begin(now);
        baro.poll(now);
        baro.update_health(now);
        LogLine line;
        if (baro.take_log_line(line) && console.data_logging_enabled()) log.write(line);
        if (health_timer.ready(now)) health.report(devices, 1, now, log);
        usleep(200);
    }
}
