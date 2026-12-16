// Test bench: every module on the board in one firmware, for tools/test_bench.py.
//
//   sensors   BNO085 IMU, MS5611 baro, MS4525DO airspeed (I2C 18/19), VL53L1X lidar
//             (I2C + XSHUT 32), PA1010D GPS (Serial2, pins 7/8). The drivers are the
//             C++ branch's (codex/cpp-hardware-comparison), already run on this board.
//   radio     XR1 A (Serial4, 16/17, flashed RX-as-TX) and XR1 B (Serial1, 0/1):
//             keyboard handset, two-way text, ping (radio_lab.h).
//   SD card   built-in slot: info, list, write, read back, record sensors to CSV
//             (sd_lab.h), 1 MiB speed test + SPI-mode probe (sd_check.h).
//   pipeline  rough flight software (pipeline.h): sensors -> state estimate ->
//             controller (SB: manual / stabilize). Reported only.
//
// Nothing in this firmware drives a motor or servo.
//
// USB serial: data lines "<stream>,t_ms,..." with "#schema" headers (same as the C++
// dashboard), radio lab lines (#rx, #link, #msg ...), SD lines (#sd, #sdcheck, sdrec).
// Commands: everything the C++ console knows (hello, schema, status, params, set,
// restart <device>, log on|off) plus rc / up / down / ping / tx (radio), sd ... and sdtest.

#include <Arduino.h>
#include <Wire.h>

#include "app/build_info.h"
#include "drivers/bno085/bno085.h"
#include "drivers/gps/gps_nmea.h"
#include "drivers/ms4525do/ms4525do.h"
#include "drivers/ms5611/ms5611.h"
#include "drivers/vl53l1x/vl53l1x.h"
#include "platform/teensy_io.h"
#include "pipeline.h"
#include "radio_lab.h"
#include "sd_check.h"
#include "sd_lab.h"
#include "services/console.h"
#include "services/health_report.h"

namespace {
using namespace ap;

class UsbLog : public LogOutput {
public:
    using LogOutput::write;
    void write(const char* s, size_t n) override {
        if (Serial) Serial.write(s, n);
    }
} logOut;

TeensyI2c bus(Wire);
Bno085Config imuConfig;
Ms5611Config baroConfig;
Ms4525Config airConfig;
Vl53l1xConfig rangeConfig;
GpsConfig gpsConfig;
Bno085 imu(imuConfig);
Ms5611 baro(bus, baroConfig);
Ms4525do air(bus, airConfig);
Vl53l1x range(rangeConfig);
uint8_t gpsBuffer[2048];
TeensyUart gpsUart(Serial2, gpsBuffer, sizeof gpsBuffer, nullptr, 0);
GpsNmea gps(gpsUart, gpsConfig);
Device* devices[] = {&imu, &baro, &air, &range, &gps};
constexpr size_t kDevices = sizeof devices / sizeof devices[0];

ParamRegistry params;
FirmwareInfo info{"test_bench", "cpp", kBuildVersion};
Console console(info, params, devices, kDevices);
HealthReporter health;
Periodic healthTimer(1000);
pl::Pipeline pipeline;
void schema(void*, LogOutput& out) {
    pl::Pipeline::schema(out);
    sdl::schema(out);
}

// 20 Hz sensor snapshot for "sd rec start" (columns: sd_lab.h kRecHeader)
void recordSample() {
    static uint32_t last = 0;
    const uint32_t now = millis();
    if (!sdl::recording() || now - last < 50) return;
    last = now;
    const auto& st = pipeline.state;
    char row[160];
    constexpr float kDeg = 57.29578f;
    snprintf(row, sizeof row, "%lu,%.2f,%.2f,%.2f,%.2f,%.1f,%.2f,%.2f,%u,%u\n", (unsigned long)now, st.roll * kDeg,
             st.pitch * kDeg, st.yaw * kDeg, st.alt_m, baro.latest().pressure_pa, air.latest().diff_pa,
             air.latest().airspeed_mps, (unsigned)range.latest().distance_mm, (unsigned)gps.latest().satellites);
    sdl::record(row);
}

// Our own line reader: radio lines (50 per second) bypass the console so they
// aren't echoed as "#cmd" lines; everything else goes to the console.
void handleLine(char* line) {
    if (rl::handleLine(line)) return;
    if (sdl::handleLine(line, logOut)) return;
    if (!strcmp(line, "sdtest")) {
        sdl::beforeSpeedTest(logOut);
        sdc::runAll(false);
        sdl::afterSpeedTest();
        return;
    }
    if (!strcmp(line, "sdspi")) {
        sdl::beforeSpeedTest(logOut);
        sdc::spiProbe();
        sdc::spiTouched = true;
        return;
    }
    if (line[0]) console.execute(line, millis(), logOut);
}

void readUsb() {
    static char line[160];
    static int n = 0;
    for (int k = 0; k < 256 && Serial.available(); ++k) {
        char c = Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            line[n] = 0;
            n = 0;
            handleLine(line);
        } else if (n < (int)sizeof line - 1) {
            line[n++] = c;
        }
    }
}
}  // namespace

void setup() {
    Serial.begin(115200);
    uint32_t start = millis();
    while (!Serial && millis() - start < 2000) {}
    rl::begin();  // radios first: RC (safe values) starts going out right away
    Wire.begin();
    Wire.setClock(400000);
    for (auto* d : devices) d->register_params(params);
    pipeline.registerParams(params);
    console.set_schema_printer(schema, nullptr);
    console.print_hello(logOut);
    console.print_schema(logOut);
    for (auto* d : devices) {
        d->begin(millis());
        rl::poll();
    }
}

void loop() {
    readUsb();
    rl::poll();
    for (auto* d : devices) {
        d->service(millis());
        LogLine line;
        if (d->take_log_line(line) && console.data_logging_enabled()) logOut.write(line);
        rl::poll();  // keep the 250 Hz RC frames on time between slow sensor reads
    }
    pipeline.step(imu, baro, air, range, gps, logOut, console.data_logging_enabled());
    recordSample();
    sdl::poll(logOut);
    if (healthTimer.ready(millis())) health.report(devices, kDevices, millis(), logOut);
}
