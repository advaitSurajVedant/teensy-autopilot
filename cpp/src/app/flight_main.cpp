// Flight firmware: wires drivers, services and the flight core into FreeRTOS tasks.
//
// Task layout (higher number = higher priority). Each bus has exactly one owner
// task, so no driver is ever touched from two tasks:
//
//   control  5  sys.loop_hz   FlightCore::step(), owns the servo outputs
//   sensors  4  every 2 ms    owns Wire: BNO085, MS5611, MS4525DO, VL53L1X
//   radio    4  every 2 ms    owns Serial1: MAVLink in/out, telemetry
//   gps      3  every 10 ms   owns Serial2
//   usb      2  every 5 ms    owns USB Serial: console in, log lines out, health report
//   sd       1  when data     owns the SD card: log file, PARAMS.TXT
//
// Tasks share data only through Mailbox (latest value) / Fifo / LineBuffer.
#include "app/build_info.h"
#include "app/rtos_util.h"

#include <SD.h>
#include <Wire.h>

#include "app/flight_core.h"
#include "config/board_pins.h"
#include "drivers/bno085/bno085.h"
#include "drivers/gps/gps_nmea.h"
#include "drivers/ms4525do/ms4525do.h"
#include "drivers/ms5611/ms5611.h"
#include "drivers/radio/mavlink_radio.h"
#include "drivers/servo/servo_outputs.h"
#include "drivers/vl53l1x/vl53l1x.h"
#include "platform/teensy_io.h"
#include "services/console.h"
#include "services/health_report.h"
#include "services/sd_logger.h"
#include "services/telemetry.h"

namespace ap {
namespace {

// ---------------------------------------------------------------- configuration
struct Settings {
    int32_t i2c_hz = 400000;
    int32_t pwm_rate_hz = 50;
    int32_t log_rc_hz = 10;    // decimation for the rc stream
    int32_t log_ctrl_hz = 20;  // est / ctrl / pwm streams
    int32_t log_sd = 1;
    Bno085Config imu;
    Ms5611Config baro;
    Ms4525Config air;
    Vl53l1xConfig range;
    GpsConfig gps;
    RadioConfig radio;
    TelemetryConfig telemetry;
    SdConfig sd;
    FlightConfig flight;
};
Settings settings;
ParamRegistry params;

// ---------------------------------------------------------------- hardware + drivers
uint8_t gps_rx_buf[1024], radio_rx_buf[2048], radio_tx_buf[2048];
TeensyI2c i2c(Wire);
TeensyUart gps_uart(Serial2, gps_rx_buf, sizeof(gps_rx_buf), nullptr, 0);
TeensyUart radio_uart(Serial1, radio_rx_buf, sizeof(radio_rx_buf), radio_tx_buf, sizeof(radio_tx_buf));

Bno085 imu(settings.imu);
Ms5611 baro(i2c, settings.baro);
Ms4525do airspeed(i2c, settings.air);
Vl53l1x range(settings.range);
GpsNmea gps(gps_uart, settings.gps);
MavlinkRadio radio(radio_uart, settings.radio);
ServoOutputs outputs;
Device* const i2c_devices[] = {&imu, &baro, &airspeed, &range};
Device* const all_devices[] = {&imu, &baro, &airspeed, &range, &gps, &radio};
constexpr size_t kDeviceCount = sizeof(all_devices) / sizeof(all_devices[0]);

FlightCore flight(settings.flight);
Telemetry telemetry(radio, params, settings.telemetry);
SdLogger sd(settings.sd);
const FirmwareInfo kInfo{"flight", "cpp", kBuildVersion};
Console console(kInfo, params, all_devices, kDeviceCount);

// ---------------------------------------------------------------- inter-task data
rtos::Mailbox<ImuSample> imu_box;
rtos::Mailbox<BaroSample> baro_box;
rtos::Mailbox<AirspeedSample> air_box;
rtos::Mailbox<RangeSample> range_box;
rtos::Mailbox<GpsSample> gps_box;
rtos::Mailbox<RcSample> rc_box;
rtos::Mailbox<VehicleState> state_box;
rtos::Mailbox<ControlStatus> status_box;
rtos::Fifo<Event, 8> event_requests;
rtos::LineBuffer<16384> usb_lines;
rtos::LineBuffer<32768> sd_lines;
volatile bool save_params_requested = false;

// Every task logs through this: the line goes to USB and to the SD card.
class RouterLog : public LogOutput {
public:
    using LogOutput::write;
    void write(const char* text, size_t len) override {
        usb_lines.push(text, len);
        if (settings.log_sd) sd_lines.push(text, len);
    }
} log_out;

// Sample lines obey "log off"; '#' lines (commands, params, state) always go out.
void log_sample(Device& d) {
    LogLine line;
    if (d.take_log_line(line) && console.data_logging_enabled()) log_out.write(line);
}

uint32_t health_bits(const Health& h, uint32_t bit) { return h.ok() ? bit : 0; }

// ---------------------------------------------------------------- tasks
void sensors_task(void*) {
    i2c.begin(static_cast<uint32_t>(settings.i2c_hz));
    for (Device* d : i2c_devices) d->begin(millis());
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        const uint32_t now = millis();
        for (Device* d : i2c_devices) {
            d->service(now);
            log_sample(*d);
        }
        // Publish only healthy data; consumers check freshness through health/t_ms.
        if (imu.health().ok()) imu_box.publish(imu.latest());
        if (baro.health().ok()) baro_box.publish(baro.latest());
        if (airspeed.health().ok()) air_box.publish(airspeed.latest());
        if (range.health().ok()) range_box.publish(range.latest());
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(2));
    }
}

void gps_task(void*) {
    gps.begin(millis());
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        const uint32_t now = millis();
        gps.service(now);
        log_sample(gps);
        gps_box.publish(gps.latest());
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
    }
}

void request_event(void*, Event e) { event_requests.push(e); }

void radio_task(void*) {
    radio.set_listener(&telemetry);
    telemetry.set_event_request(request_event, nullptr);
    radio.begin(millis());
    Periodic stats_timer(1000), rc_log_timer(100);
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        const uint32_t now = millis();
        radio.service(now);
        RcSample rc;
        if (radio.take(rc)) rc_box.publish(rc);

        rc_log_timer.set_period(settings.log_rc_hz > 0 ? 1000 / settings.log_rc_hz : 0);
        if (rc_log_timer.ready(now)) log_sample(radio);

        VehicleState state;
        ControlStatus status;
        state_box.peek(state);
        status_box.peek(status);
        const uint32_t healthy = health_bits(imu.health(), MAV_SYS_STATUS_SENSOR_3D_GYRO) |
                                 health_bits(baro.health(), MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE) |
                                 health_bits(airspeed.health(), MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE) |
                                 health_bits(gps.health(), MAV_SYS_STATUS_SENSOR_GPS) |
                                 (radio.has_rc() ? static_cast<uint32_t>(MAV_SYS_STATUS_SENSOR_RC_RECEIVER) : 0u);
        telemetry.tick(now, state, status, healthy);

        if (stats_timer.ready(now) && console.data_logging_enabled()) {
            LogLine line;
            radio.stats(now).log(line);
            log_out.write(line);
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(2));
    }
}

void control_task(void*) {
    const uint32_t period_ms = 1000 / static_cast<uint32_t>(settings.flight.loop_hz);
    Periodic log_timer(settings.log_ctrl_hz > 0 ? 1000 / settings.log_ctrl_hz : 0);
    FlightCore::Output out;
    uint32_t missed = 0;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        const uint32_t now = millis();
        const uint32_t start_us = micros();

        Event e;
        while (event_requests.pop(e)) flight.request(e);

        // Gather the latest data from every sensor task.
        SensorInputs in;
        in.imu_ok = imu_box.peek(in.imu) && imu.health().ok();
        in.baro_ok = baro_box.peek(in.baro) && baro.health().ok();
        in.baro_fresh = in.baro_ok;
        in.air_ok = air_box.peek(in.air) && airspeed.health().ok();
        in.range_ok = range_box.peek(in.range) && range.health().ok();
        in.gps_ok = gps_box.peek(in.gps) && gps.health().ok();
        RcSample rc;
        const bool have_rc = rc_box.peek(rc);
        const uint32_t rc_age = have_rc ? elapsed(now, rc.t_ms) : 0xFFFFFFFFu;

        flight.step(in, rc, rc_age, now, out);

        for (int ch = 0; ch < ServoOutputs::kChannels; ++ch) {
            if (out.pulses[ch] == 0) outputs.off(ch);
            else outputs.write(ch, out.pulses[ch]);
        }

        out.status.loop_us = micros() - start_us;
        out.status.missed = missed;
        state_box.publish(out.state);
        status_box.publish(out.status);

        for (int i = 0; i < out.change_count; ++i) {
            LogLine line;
            log_state_event(out.changes[i], now, line);
            log_out.write(line);  // state changes are always logged
        }
        if (log_timer.ready(now) && console.data_logging_enabled()) {
            LogLine line;
            out.state.log(line);
            log_out.write(line);
            out.status.log(line, to_string(flight.state()));
            log_out.write(line);
            line.start("pwm", now);
            for (uint16_t p : out.pulses) line.u(p);
            log_out.write(line);
        }

        const TickType_t before = wake;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(period_ms));
        if (xTaskGetTickCount() - before > pdMS_TO_TICKS(period_ms) * 2) ++missed;
    }
}

void usb_task(void*) {
    static char chunk[512];
    Periodic health_timer(1000);
    HealthReporter reporter;
    for (;;) {
        const uint32_t now = millis();
        while (arduino::Serial.available() > 0) console.feed(static_cast<char>(arduino::Serial.read()), now, log_out);
        if (health_timer.ready(now)) {
            reporter.report(all_devices, kDeviceCount, now, log_out);
            if (usb_lines.dropped() || sd_lines.dropped()) {
                LogLine line("#dropped", now);
                line.u(usb_lines.dropped()).u(sd_lines.dropped());
                log_out.write(line);
            }
        }
        // Drain queued lines. If nobody is listening on USB, they are discarded.
        size_t n;
        while ((n = usb_lines.pop(chunk, sizeof(chunk), 0)) > 0) {
            if (arduino::Serial.dtr()) arduino::Serial.write(chunk, n);
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void sd_task(void*) {
    static char chunk[512];
    if (sd.begin()) {
        LogLine line("#sd_file", millis());
        line.s(sd.file_name());
        log_out.write(line);
    }
    Periodic stats_timer(1000), retry_timer(5000);
    for (;;) {
        const size_t n = sd_lines.pop(chunk, sizeof(chunk), pdMS_TO_TICKS(50));
        const uint32_t now = millis();
        if (n > 0) sd.write(chunk, n);
        sd.flush_if_due(now);
        if (!sd.ok() && settings.sd.enabled && retry_timer.ready(now)) sd.begin();
        if (save_params_requested) {
            save_params_requested = false;
            LogLine line("#params_saved", now);
            line.u(sd.save_params(params));
            log_out.write(line);
        }
        if (stats_timer.ready(now) && console.data_logging_enabled()) {
            SdStats stats = sd.take_stats(now);
            stats.dropped = sd_lines.dropped();
            LogLine line;
            stats.log(line);
            log_out.write(line);
        }
    }
}

// ---------------------------------------------------------------- console extras
void cmd_save(void*, int, char**, uint32_t, LogOutput& out) {
    save_params_requested = true;
    out.write("#ok,saving PARAMS.TXT\n");
}

void cmd_arm(void*, int argc, char** argv, uint32_t, LogOutput& out) {
    if (!settings.flight.console_arm) {
        out.write("#error,console arming is off (set sys.console_arm 1, bench use only, props off)\n");
        return;
    }
    event_requests.push(argc > 0 && argv[0][0] == 'd' ? Event::DisarmRequest : Event::ArmRequest);
    out.write("#ok,request sent to state machine\n");
}

void cmd_tasks(void*, int, char**, uint32_t now, LogOutput& out) {
    TaskStatus_t status[10];
    const UBaseType_t n = uxTaskGetSystemState(status, 10, nullptr);
    for (UBaseType_t i = 0; i < n; ++i) {
        LogLine line("#task", now);
        line.s(status[i].pcTaskName).u(status[i].uxCurrentPriority).u(status[i].usStackHighWaterMark * 4);
        out.write(line);
    }
}

void cmd_state(void*, int, char**, uint32_t now, LogOutput& out) {
    LogLine line("#state", now);
    line.s(to_string(flight.state()));  // read-only peek at a byte owned by the control task
    out.write(line);
}

void print_extra_schema(void*, LogOutput& out) {
    write_schema(out, RadioStats::kStream, RadioStats::kFields);
    write_schema(out, VehicleState::kStream, VehicleState::kFields);
    write_schema(out, ControlStatus::kStream, ControlStatus::kFields);
    write_schema(out, StateEvent::kStream, StateEvent::kFields);
    write_schema(out, "pwm", "ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8,ch9,ch10,ch11,ch12");
    write_schema(out, SdStats::kStream, SdStats::kFields);
}

// ---------------------------------------------------------------- startup
StaticTask_t task_blocks[6];
StackType_t stacks[6][2048];

void start_task(int i, TaskFunction_t fn, const char* name, UBaseType_t priority) {
    configASSERT(xTaskCreateStatic(fn, name, 2048, nullptr, priority, stacks[i], &task_blocks[i]));
}

void register_all_params() {
    params.add_int("i2c.hz", &settings.i2c_hz, 100000, 1000000, "I2C clock", kParamReboot);
    params.add_int("pwm.rate_hz", &settings.pwm_rate_hz, 40, 400, "servo frame rate", kParamReboot);
    params.add_int("log.rc_hz", &settings.log_rc_hz, 0, 100, "rc stream rate");
    params.add_int("log.ctrl_hz", &settings.log_ctrl_hz, 0, 100, "est/ctrl/pwm stream rate", kParamReboot);
    params.add_int("log.sd", &settings.log_sd, 0, 1, "also log to SD");
    for (Device* d : all_devices) d->register_params(params);
    telemetry.register_params(params);
    flight.register_params(params);
}

}  // namespace
}  // namespace ap

void setup() {
    using namespace ap;
    arduino::Serial.begin(115200);
    // Outputs low before anything else: no pulses until the control task decides.
    outputs.begin(static_cast<uint32_t>(settings.pwm_rate_hz));

    register_all_params();
    imu_box.init(); baro_box.init(); air_box.init(); range_box.init(); gps_box.init(); rc_box.init();
    state_box.init(); status_box.init(); event_requests.init(); usb_lines.init(); sd_lines.init();

    console.add_command("save", "save  (write PARAMS.TXT)", cmd_save, nullptr);
    console.add_command("arm", "arm | disarm  (needs sys.console_arm 1)", cmd_arm, nullptr);
    console.add_command("disarm", "disarm", cmd_arm, nullptr);
    console.add_command("tasks", "tasks  (stack headroom per task)", cmd_tasks, nullptr);
    console.add_command("state", "state  (current flight state)", cmd_state, nullptr);
    console.set_schema_printer(print_extra_schema, nullptr);

    console.print_hello(log_out);
    const int loaded = sd.load_params(params, log_out);  // before any device starts
    LogLine line("#params_loaded", millis());
    line.u(static_cast<uint32_t>(loaded)).u(params.rejected());
    log_out.write(line);
    console.print_schema(log_out);

    // Restart the servo timers if PARAMS.TXT changed the frame rate.
    outputs.begin(static_cast<uint32_t>(settings.pwm_rate_hz));

    start_task(0, control_task, "control", 5);
    start_task(1, sensors_task, "sensors", 4);
    start_task(2, radio_task, "radio", 4);
    start_task(3, gps_task, "gps", 3);
    start_task(4, usb_task, "usb", 2);
    start_task(5, sd_task, "sd", 1);
    vTaskStartScheduler();
    // Only reached if the scheduler could not start; outputs are already low.
}

void loop() {}
