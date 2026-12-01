// Bring-up firmware for ONE peripheral at a time (no RTOS, nothing else running).
//
// Build/upload with one of the bench_* PlatformIO environments, e.g.
//     pio run -e bench_baro -t upload
// or let tools/bench.py do it and record a report. Plug in only that sensor.
//
// Over USB serial (any terminal, 115200) it prints:
//   #hello / #schema lines, then one CSV line per sample, then once a second a
//   "health" line with state, counters and the measured sample rate.
// Type "help" for commands; "set <param> <value>" changes the device's config
// live and the change is recorded in the log ("#param_set").
//
// The target is chosen at compile time with -D BENCH_<NAME> (see platformio.ini).
#include <Arduino.h>
#include <Wire.h>

#include "app/build_info.h"
#include "config/board_pins.h"
#include "core/time.h"
#include "platform/teensy_io.h"
#include "services/console.h"
#include "services/health_report.h"

#if defined(BENCH_IMU)
#include "drivers/bno085/bno085.h"
#elif defined(BENCH_BARO)
#include "drivers/ms5611/ms5611.h"
#elif defined(BENCH_AIRSPEED)
#include "drivers/ms4525do/ms4525do.h"
#elif defined(BENCH_RANGE)
#include "drivers/vl53l1x/vl53l1x.h"
#elif defined(BENCH_GPS)
#include "drivers/gps/gps_nmea.h"
#elif defined(BENCH_RADIO)
#include "drivers/radio/mavlink_radio.h"
#include "services/telemetry.h"
#elif defined(BENCH_SD)
#include "services/sd_logger.h"
#elif defined(BENCH_PWM)
#include "drivers/servo/servo_outputs.h"
#else
#error "Define one BENCH_<NAME> (see platformio.ini)"
#endif

namespace {

using namespace ap;

// Bench firmware writes straight to USB serial.
class UsbLog : public LogOutput {
public:
    using LogOutput::write;
    void write(const char* text, size_t len) override { Serial.write(text, len); }
} usb_log;

ParamRegistry params;
int32_t i2c_hz = 400000;

// ------------------------------------------------------------------ the device under test
#if defined(BENCH_IMU)
constexpr const char* kName = "bench_imu";
Bno085Config config;
Bno085 device(config);
#elif defined(BENCH_BARO)
constexpr const char* kName = "bench_baro";
TeensyI2c i2c(Wire);
Ms5611Config config;
Ms5611 device(i2c, config);
#elif defined(BENCH_AIRSPEED)
constexpr const char* kName = "bench_airspeed";
TeensyI2c i2c(Wire);
Ms4525Config config;
Ms4525do device(i2c, config);
#elif defined(BENCH_RANGE)
constexpr const char* kName = "bench_range";
Vl53l1xConfig config;
Vl53l1x device(config);
#elif defined(BENCH_GPS)
constexpr const char* kName = "bench_gps";
uint8_t rx_buf[1024];
TeensyUart uart(Serial2, rx_buf, sizeof(rx_buf), nullptr, 0);
GpsConfig config;
GpsNmea device(uart, config);
#elif defined(BENCH_RADIO)
constexpr const char* kName = "bench_radio";
uint8_t rx_buf[2048], tx_buf[2048];
TeensyUart uart(Serial1, rx_buf, sizeof(rx_buf), tx_buf, sizeof(tx_buf));
RadioConfig config;
MavlinkRadio device(uart, config);
TelemetryConfig telemetry_config;
Telemetry telemetry(device, params, telemetry_config);
#elif defined(BENCH_SD)
constexpr const char* kName = "bench_sd";
#elif defined(BENCH_PWM)
constexpr const char* kName = "bench_pwm";
#endif

const FirmwareInfo kInfo{kName, "cpp", kBuildVersion};

#if defined(BENCH_SD) || defined(BENCH_PWM)
// SD and PWM are not sensors; they get a small Device adapter so the console and
// health reporting work the same way.
class BenchDevice : public Device {
public:
    using Device::Device;
    void begin(uint32_t now) override { health_.starting(now); }
    void poll(uint32_t) override {}
    uint32_t stale_after_ms() const override { return 3000; }
    void good(uint32_t now) { health_.sample_ok(now); }
    void bad(uint32_t now) { health_.error(now, 1); }
};
#endif

#if defined(BENCH_SD)
BenchDevice device("sd");
SdConfig sd_config;
SdLogger sd(sd_config);
int32_t test_kb = 1024;     // self-test size
int32_t lines_per_s = 200;  // synthetic logging load
uint32_t line_counter = 0;
#elif defined(BENCH_PWM)
BenchDevice device("pwm");
ServoOutputs outputs;
int32_t rate_hz = 50;
int32_t loop_pin = 0;  // jumper an output to this pin to measure the pulse (0 = off)
bool armed = false;
int sweep_channel = -1;  // -1 none, 0..11 one channel, 12 all
uint32_t sweep_start = 0;
volatile uint32_t loop_rise_us = 0, loop_width_us = 0, loop_count = 0;
void loop_isr() {
    const uint32_t t = micros();
    if (digitalReadFast(static_cast<uint8_t>(loop_pin))) {
        loop_rise_us = t;
    } else if (loop_rise_us != 0) {
        loop_width_us = t - loop_rise_us;
        ++loop_count;
    }
}
#endif

Device* const devices[] = {&device};
Console console(kInfo, params, devices, 1);
HealthReporter health;
Periodic health_timer(1000);

// ------------------------------------------------------------------ target-specific extras
#if defined(BENCH_GPS)
Periodic stat_timer(1000);
void print_schema_extra(void*, LogOutput& out) { write_schema(out, "gpsstat", "bytes,sentences,checksum_errors,baud"); }
void extra_loop(uint32_t now) {
    if (stat_timer.ready(now)) {
        LogLine line("gpsstat", now);
        line.u(device.parser().bytes()).u(device.parser().sentences()).u(device.parser().checksum_errors());
        line.u(device.current_baud());
        usb_log.write(line);
        // What the wire actually carries (',' shown as ';'). Readable NMEA = wiring OK;
        // garbage = wrong baud; nothing = no signal on pin 0 (check TX->RX1 and power).
        char text[64];
        device.parser().recent(text, sizeof(text));
        LogLine raw("#gpsraw", now);
        raw.s(text);
        usb_log.write(raw);
    }
}
#elif defined(BENCH_RADIO)
Periodic stat_timer(1000);
void print_schema_extra(void*, LogOutput& out) { write_schema(out, RadioStats::kStream, RadioStats::kFields); }
void extra_loop(uint32_t now) {
    // A ground station connected to the ELRS TX sees this "vehicle" and can read params.
    VehicleState state;
    state.t_ms = now;
    ControlStatus status;
    telemetry.tick(now, state, status, 0);
    if (stat_timer.ready(now)) {
        LogLine line;
        device.stats(now).log(line);
        usb_log.write(line);
    }
}
#elif defined(BENCH_SD)
Periodic stat_timer(1000), line_timer(5);
void run_self_test(uint32_t now) {
    float wr = 0, rd = 0;
    const bool ok = sd.self_test(static_cast<uint32_t>(test_kb) * 1024, wr, rd);
    LogLine line("sdtest", now);
    line.u(ok).u(static_cast<uint32_t>(test_kb)).f(wr, 1).f(rd, 1);
    usb_log.write(line);
    if (ok) device.good(now);
    else device.bad(now);
}
void cmd_sdtest(void*, int, char**, uint32_t now, LogOutput&) { run_self_test(now); }
void print_schema_extra(void*, LogOutput& out) {
    write_schema(out, "sdtest", "ok,kib,write_kBps,read_kBps");
    write_schema(out, SdStats::kStream, SdStats::kFields);
}
void extra_setup() {
    params.add_int("sd.test_kb", &test_kb, 16, 65536, "self-test size, KiB");
    params.add_int("sd.lines_s", &lines_per_s, 0, 5000, "synthetic log lines per second");
    params.add_int("sd.flush_ms", &sd_config.flush_ms, 10, 10000, "flush interval");
    console.add_command("sdtest", "sdtest  (write/read/verify a test file)", cmd_sdtest, nullptr);
}
void extra_begin(uint32_t now) {
    run_self_test(now);
    if (sd.begin()) {
        LogLine line("#sd_file", now);
        line.s(sd.file_name());
        usb_log.write(line);
    }
}
void extra_loop(uint32_t now) {
    line_timer.set_period(lines_per_s > 0 ? 1000 / static_cast<uint32_t>(lines_per_s) : 0);
    if (line_timer.ready(now)) {  // a realistic log line, like the flight firmware writes
        LogLine line("synthetic", now);
        line.u(++line_counter).f(101325.0f, 1).f(0.12345f, 5).f(-0.98765f, 5).f(23.45f, 2);
        line.finish();
        if (!sd.write(line.c_str(), line.size())) device.bad(now);
    }
    sd.flush_if_due(now);
    if (stat_timer.ready(now)) {
        const SdStats s = sd.take_stats(now);
        if (s.ok) device.good(now);
        LogLine line;
        s.log(line);
        usb_log.write(line);
    }
}
#elif defined(BENCH_PWM)
Periodic pwm_log_timer(100);
void cmd_arm(void*, int argc, char** argv, uint32_t now, LogOutput& out) {
    armed = argv[0][0] == 'a';
    (void)argc;
    if (!armed) {
        outputs.all_off();
        sweep_channel = -1;
    }
    out.write(armed ? "#ok,ARMED: outputs live. Remove propellers!\n" : "#ok,disarmed, all outputs off\n");
    LogLine line("#armed", now);
    line.u(armed);
    out.write(line);
}
void cmd_pwm(void*, int argc, char** argv, uint32_t, LogOutput& out) {
    if (!armed) return out.write("#error,arm first\n");
    if (argc != 3) return out.write("#error,usage: pwm <ch 1-12|all> <us|off>\n");
    const bool all = strcmp(argv[1], "all") == 0;
    const int ch = atoi(argv[1]) - 1;
    const bool off = strcmp(argv[2], "off") == 0;
    const int us = atoi(argv[2]);
    sweep_channel = -1;
    for (int i = 0; i < ServoOutputs::kChannels; ++i) {
        if (!all && i != ch) continue;
        if (off) outputs.off(i);
        else if (!outputs.write(i, static_cast<uint16_t>(us))) return out.write("#error,500..2500 us\n");
    }
    out.write("#ok,pwm\n");
}
void cmd_sweep(void*, int argc, char** argv, uint32_t now, LogOutput& out) {
    if (!armed) return out.write("#error,arm first\n");
    if (argc != 2) return out.write("#error,usage: sweep <ch 1-12|all>\n");
    sweep_channel = strcmp(argv[1], "all") == 0 ? ServoOutputs::kChannels : atoi(argv[1]) - 1;
    sweep_start = now;
    out.write("#ok,sweeping 1000->2000->1000 us over 4 s\n");
}
void print_schema_extra(void*, LogOutput& out) {
    write_schema(out, "pwm", "armed,ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8,ch9,ch10,ch11,ch12,loop_us,loop_count");
}
void extra_setup() {
    params.add_int("pwm.rate_hz", &rate_hz, 40, 400, "frame rate", kParamRestartDevice);
    params.add_int("pwm.loop_pin", &loop_pin, 0, 41, "loopback input pin, 0 = off", kParamRestartDevice);
    console.add_command("arm", "arm | disarm  (enables outputs; PROPS OFF)", cmd_arm, nullptr);
    console.add_command("disarm", "disarm", cmd_arm, nullptr);
    console.add_command("pwm", "pwm <ch|all> <us|off>", cmd_pwm, nullptr);
    console.add_command("sweep", "sweep <ch|all>", cmd_sweep, nullptr);
}
void extra_begin(uint32_t now) {
    outputs.begin(static_cast<uint32_t>(rate_hz));
    armed = false;
    if (loop_pin > 0) {
        pinMode(static_cast<uint8_t>(loop_pin), INPUT);
        attachInterrupt(digitalPinToInterrupt(static_cast<uint8_t>(loop_pin)), loop_isr, CHANGE);
    }
    device.good(now);
}
void extra_loop(uint32_t now) {
    if (sweep_channel >= 0) {
        const uint32_t t = (now - sweep_start) % 4000;
        const uint16_t us = static_cast<uint16_t>(t < 2000 ? 1000 + t / 2 : 2000 - (t - 2000) / 2);
        for (int i = 0; i < ServoOutputs::kChannels; ++i) {
            if (sweep_channel == ServoOutputs::kChannels || i == sweep_channel) outputs.write(i, us);
        }
    }
    if (loop_count > 0 || loop_pin == 0) device.good(now);
    if (pwm_log_timer.ready(now) && console.data_logging_enabled()) {
        LogLine line("pwm", now);
        line.u(armed);
        for (int i = 0; i < ServoOutputs::kChannels; ++i) line.u(outputs.pulse(i));
        line.u(loop_width_us).u(loop_count);
        usb_log.write(line);
    }
}
#endif

#if defined(BENCH_AIRSPEED)
// Bench-only transport evidence, independent of MS4525 pressure decoding.
void cmd_airdiag(void*, int, char**, uint32_t now, LogOutput& out) {
    out.write("#airdiag_fields,clock_hz,address_decimal,write_ack,read_count,raw_bytes...\n");
    for (uint32_t hz : {100000u, 400000u}) {
        Wire.setClock(hz);
        for (uint8_t address = 1; address < 127; ++address) {
            Wire.beginTransmission(address);
            const bool ack = Wire.endTransmission() == 0;
            if (ack) {
                LogLine line("#i2c_ack", now);
                line.u(hz).u(address);
                out.write(line);
            }
            if (address != 0x28) continue;
            const int n = Wire.requestFrom(address, static_cast<uint8_t>(4));
            LogLine line("#airdiag", now);
            line.u(hz).u(address).u(ack).u(n);
            while (Wire.available()) line.u(Wire.read());
            out.write(line);
        }
    }
    Wire.setClock(static_cast<uint32_t>(i2c_hz));
    device.begin(millis());
}
#endif
#if !defined(BENCH_SD) && !defined(BENCH_PWM)
void extra_setup() {
#if defined(BENCH_AIRSPEED)
    console.add_command("airdiag", "airdiag: scan and read 0x28 at 100/400 kHz", cmd_airdiag, nullptr);
#endif
}
void extra_begin(uint32_t) {}
#endif
#if !defined(BENCH_GPS) && !defined(BENCH_RADIO) && !defined(BENCH_SD) && !defined(BENCH_PWM)
void print_schema_extra(void*, LogOutput&) {}
void extra_loop(uint32_t) {}
#endif

void start_device(uint32_t now) {
    device.begin(now);
    extra_begin(now);
}

}  // namespace

void setup() {
    Serial.begin(115200);
    const uint32_t wait_start = millis();
    while (!Serial && millis() - wait_start < 3000) {
    }
    Wire.begin();
    params.add_int("i2c.hz", &i2c_hz, 100000, 1000000, "I2C clock (restart to apply)", kParamRestartDevice);
    Wire.setClock(static_cast<uint32_t>(i2c_hz));
    device.register_params(params);
#if defined(BENCH_RADIO)
    device.set_listener(&telemetry);
    telemetry.register_params(params);
#endif
    extra_setup();
    console.set_schema_printer(print_schema_extra, nullptr);
    console.print_hello(usb_log);
    console.print_schema(usb_log);
    start_device(millis());
}

void loop() {
    const uint32_t now = millis();
    while (Serial.available() > 0) console.feed(static_cast<char>(Serial.read()), now, usb_log);

    if (device.take_restart_request()) {  // "restart <name>": apply changed parameters
        Wire.setClock(static_cast<uint32_t>(i2c_hz));
        start_device(now);
        usb_log.write("#ok,restarted\n");
    }
    device.poll(now);
    device.update_health(now);

    LogLine line;
    if (device.take_log_line(line) && console.data_logging_enabled()) usb_log.write(line);
    extra_loop(now);

    if (health_timer.ready(now)) health.report(devices, 1, now, usb_log);
}
