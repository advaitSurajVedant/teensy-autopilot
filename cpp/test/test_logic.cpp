// State machine, algorithms, params, console, telemetry and the full flight pipeline.
#include <cmath>
#include <cstring>
#include <string>

#include "algorithms/estimator.h"
#include "algorithms/mixer.h"
#include "algorithms/pid.h"
#include "app/flight_core.h"
#include "core/log_line.h"
#include "core/params.h"
#include "core/time.h"
#include "drivers/radio/mavlink_radio.h"
#include "fakes.h"
#include "services/console.h"
#include "services/health_report.h"
#include "services/telemetry.h"
#include "state_machine/event_detector.h"
#include "state_machine/state_machine.h"
#include "test_framework.h"

using namespace ap;

// ---------------------------------------------------------------- core
TEST(periodic_skips_missed_periods) {
    Periodic p(10);
    CHECK(p.ready(0));
    CHECK(!p.ready(5));
    CHECK(p.ready(10));
    CHECK(p.ready(45));  // late: fires once, counts 2 missed
    CHECK(p.missed() == 2);
    CHECK(!p.ready(49));
    CHECK(p.ready(50));
}

TEST(time_is_wrap_safe) {
    CHECK(time_reached(5, 0xFFFFFFF0u));
    CHECK(!time_reached(0xFFFFFFF0u, 5));
    CHECK(elapsed(5, 0xFFFFFFFBu) == 10);
}

TEST(log_line_format) {
    LogLine l("baro", 1234);
    l.f(101325.04f, 1).u(7).s("ok");
    CHECK(std::string(l.finish()) == "baro,1234,101325.0,7,ok\n");
}

TEST(params_set_get_range_and_file_lines) {
    ParamRegistry r;
    float gain = 1.0f;
    int32_t osr = 4096;
    CHECK(r.add_float("stab.roll_kp", &gain, 0, 10, "P"));
    CHECK(r.add_int("baro.osr", &osr, 256, 4096, "osr"));
    CHECK(!r.add_int("baro.osr", &osr, 0, 1, "duplicate"));
    CHECK(!r.add_int("this.name.is.way.too.long", &osr, 0, 1, "too long"));
    CHECK(r.rejected() == 2);
    CHECK(r.set("stab.roll_kp", 2.5f) == SetResult::Ok && gain == 2.5f);
    CHECK(r.set("stab.roll_kp", 20.0f) == SetResult::OutOfRange && gain == 2.5f);
    CHECK(r.set_from_text("baro.osr", "1024") == SetResult::Ok && osr == 1024);
    CHECK(r.set_from_text("baro.osr", "abc") == SetResult::BadValue);
    CHECK(r.apply_line("baro.osr = 512\r") == SetResult::Ok && osr == 512);
    CHECK(r.apply_line("# comment") == SetResult::Ok);
    CHECK(r.apply_line("nope=1") == SetResult::UnknownName);
    char buf[48];
    r.format_line(*r.find("baro.osr"), buf, sizeof(buf));
    CHECK(std::string(buf) == "baro.osr=512\n");
}

// ---------------------------------------------------------------- state machine
static Conditions ready_conditions() {
    Conditions c;
    c.sensors_ready = c.attitude_ok = c.rc_ok = c.throttle_low = true;
    return c;
}

TEST(state_machine_normal_sequence) {
    StateMachine m;
    Conditions c = ready_conditions();
    CHECK(m.state() == FlightState::Boot);
    CHECK(m.dispatch(Event::BootDone, c) && m.state() == FlightState::Preflight);
    CHECK(m.dispatch(Event::SensorsReady, c) && m.state() == FlightState::Disarmed);
    CHECK(!m.info().outputs_armed);
    CHECK(m.dispatch(Event::ArmRequest, c) && m.state() == FlightState::Manual);
    CHECK(m.info().outputs_armed);
    CHECK(m.dispatch(Event::SelectStabilize, c) && m.state() == FlightState::Stabilize);
    CHECK(!m.dispatch(Event::SelectStabilize, c));  // already there
    CHECK(m.dispatch(Event::RcLost, c) && m.state() == FlightState::Failsafe);
    CHECK(m.dispatch(Event::RcRestored, c) && m.state() == FlightState::Manual);
    CHECK(m.dispatch(Event::DisarmRequest, c) && m.state() == FlightState::Disarmed);
}

TEST(state_machine_guards_refuse_unsafe_requests) {
    StateMachine m;
    Conditions c = ready_conditions();
    m.dispatch(Event::BootDone, c);
    m.dispatch(Event::SensorsReady, c);
    c.throttle_low = false;
    CHECK(!m.dispatch(Event::ArmRequest, c));
    CHECK(m.last_rejected());
    c.throttle_low = true;
    c.sensors_ready = false;
    CHECK(!m.dispatch(Event::ArmRequest, c));
    c = ready_conditions();
    m.dispatch(Event::ArmRequest, c);
    c.attitude_ok = false;
    CHECK(!m.dispatch(Event::SelectStabilize, c));  // no stabilize without attitude
    c.throttle_low = false;
    CHECK(!m.dispatch(Event::DisarmRequest, c));  // don't cut motors mid-throttle by accident
}

TEST(state_machine_custom_table) {
    // Proves the engine is generic: a two-row table of our own.
    static const Transition table[] = {
        {FlightState::Boot, Event::BootDone, nullptr, FlightState::Disarmed},
        {FlightState::Any, Event::RcLost, nullptr, FlightState::Failsafe},
    };
    StateMachine m(table, 2);
    Conditions c;
    m.dispatch(Event::BootDone, c);
    CHECK(m.state() == FlightState::Disarmed);
    CHECK(m.dispatch(Event::RcLost, c) && m.state() == FlightState::Failsafe);
}

TEST(event_detector_requires_arm_switch_toggle) {
    RcMapConfig cfg;
    EventDetector d(cfg);
    RcSample rc;
    rc.ch[2] = 1000;  // throttle low
    rc.ch[4] = 2000;  // arm switch already UP at power-on
    Conditions c;
    Event ev[8];
    auto has = [&](int n, Event e) {
        for (int i = 0; i < n; ++i)
            if (ev[i] == e) return true;
        return false;
    };
    int n = d.update(rc, 0, true, true, c, ev);
    CHECK(has(n, Event::BootDone) && has(n, Event::SensorsReady) && has(n, Event::RcRestored));
    CHECK(!has(n, Event::ArmRequest));
    n = d.update(rc, 0, true, true, c, ev);
    CHECK(!has(n, Event::ArmRequest));  // still up, never seen low
    rc.ch[4] = 1000;
    n = d.update(rc, 0, true, true, c, ev);
    rc.ch[4] = 2000;
    n = d.update(rc, 0, true, true, c, ev);
    CHECK(has(n, Event::ArmRequest));
    n = d.update(rc, 600, true, true, c, ev);  // RC times out
    CHECK(has(n, Event::RcLost) && !c.rc_ok);
}

// Feeds an EventDetector one RC frame and says whether it asked to arm or disarm.
struct ArmSwitch {
    RcMapConfig cfg;
    EventDetector detector{cfg};
    bool arm = false, disarm = false;

    void step(uint16_t switch_us, uint16_t throttle_us, uint32_t rc_age_ms = 0) {
        RcSample rc;
        rc.ch[2] = throttle_us;
        rc.ch[4] = switch_us;
        Conditions c;
        Event ev[EventDetector::kMaxEvents];
        const int n = detector.update(rc, rc_age_ms, true, true, c, ev);
        arm = disarm = false;
        for (int i = 0; i < n; ++i) {
            arm = arm || ev[i] == Event::ArmRequest;
            disarm = disarm || ev[i] == Event::DisarmRequest;
        }
    }
};

TEST(arm_switch_down_disarms_after_a_dropout) {
    ArmSwitch s;
    s.step(1000, 1000);
    s.step(2000, 1000);
    CHECK(s.arm);
    // Switch still up when RC comes back: nothing until it's moved, then it disarms at once.
    s.step(2000, 1000, 600);
    s.step(2000, 1000);
    CHECK(!s.arm && !s.disarm);
    s.step(1000, 1000);
    CHECK(s.disarm);
    s.step(2000, 1000);
    CHECK(s.arm);
    // Switch moved down while RC was lost: disarms as soon as RC is back.
    s.step(2000, 1000, 600);
    s.step(1000, 1000);
    CHECK(s.disarm);
    // Switch down before and after a dropout: it didn't move.
    s.step(1000, 1000, 600);
    s.step(1000, 1000);
    CHECK(!s.disarm);
}

TEST(refused_disarm_is_sent_again_at_low_throttle) {
    ArmSwitch s;
    s.step(1000, 1000);
    s.step(2000, 1000);
    s.step(1000, 1600);
    CHECK(s.disarm);  // sent at the flip, so the refusal is logged
    s.step(1000, 1600);
    CHECK(!s.disarm);  // throttle still up
    s.step(1000, 1000);
    CHECK(s.disarm);  // sent again once the throttle is down
    s.step(1000, 1000);
    CHECK(!s.disarm);
    // Moving the switch back up cancels it.
    s.step(2000, 1000);
    s.step(1000, 1600);
    s.step(2000, 1600);
    s.step(2000, 1000);
    CHECK(!s.disarm);
    // With the switch down the whole time, the throttle alone never disarms.
    ArmSwitch down;
    down.step(1000, 1000);
    down.step(1000, 1600);
    down.step(1000, 1000);
    CHECK(!down.disarm);
}

// ---------------------------------------------------------------- algorithms
TEST(pid_p_i_d_and_limits) {
    PidGains g{2.0f, 1.0f, 0.5f, 0.1f, 1.0f};
    Pid pid(g);
    CHECK_NEAR(pid.update(0.1f, 0.0f, 0.01f), 0.2 + 0.001, 1e-6);
    CHECK_NEAR(pid.update(0.0f, 1.0f, 0.01f), 0.001 - 0.5, 1e-6);  // D on measurement
    for (int i = 0; i < 1000; ++i) pid.update(1.0f, 0.0f, 0.01f);
    CHECK_NEAR(pid.integral(), 0.1, 1e-6);
    CHECK_NEAR(pid.update(5.0f, 0.0f, 0.01f), 1.0, 1e-6);
}

TEST(quaternion_to_euler_known_rotations) {
    float r, p, y;
    const float h = std::sqrt(0.5f);
    estimation::quaternion_to_euler(h, h, 0, 0, r, p, y);  // 90 deg roll
    CHECK_NEAR(r, M_PI / 2, 1e-5);
    estimation::quaternion_to_euler(h, 0, 0, h, r, p, y);  // 90 deg yaw
    CHECK_NEAR(y, M_PI / 2, 1e-5);
    CHECK_NEAR(estimation::pressure_altitude(101325.0f - 120.0f, 101325.0f), 10.0, 0.2);  // ~12 Pa/m
}

TEST(estimator_applies_mounting_rotation) {
    AhrsEstimatorConfig cfg;
    cfg.mount_yaw_deg = 90;  // board mounted rotated 90 deg
    AhrsEstimator est(cfg);
    SensorInputs in;
    in.imu_ok = true;
    const float h = std::sqrt(0.5f);
    in.imu.qw = h;
    in.imu.qz = h;  // sensor reads 90 deg yaw
    VehicleState s;
    est.update(in, 0, s);
    CHECK_NEAR(s.yaw, 0.0, 1e-5);  // vehicle faces 0
}

TEST(mixer_functions_reverse_and_disarmed) {
    MixerConfig cfg;  // 1 ail, 2 ele, 3 thr, 4 rud
    cfg.ch[1].reverse = 1;
    cfg.ch[4].function = static_cast<int32_t>(ChannelFunction::ElevonLeft);
    cfg.ch[5].function = static_cast<int32_t>(ChannelFunction::RcPassthrough1) + 5;  // RC ch6
    Mixer m(cfg);
    ControlOutput out{0.5f, 1.0f, -1.0f, 0.25f};
    PilotInput pilot;
    pilot.raw[5] = 1777;
    uint16_t p[MixerConfig::kChannels];
    m.mix(out, pilot, true, p);
    CHECK(p[0] == 1750);  // trim + 0.5 * 500
    CHECK(p[1] == 1000);  // full up, reversed
    CHECK(p[2] == 1250);  // 25 % throttle
    CHECK(p[3] == 1000);  // full left rudder
    CHECK(p[4] == 2000);  // elevon: pitch 1 + roll 0.5 clamps to 1
    CHECK(p[5] == 1777);  // passthrough
    CHECK(p[6] == 0);     // unassigned: no pulses
    m.mix(out, pilot, false, p);
    CHECK(p[0] == 1500 && p[2] == 1000 && p[4] == 0);  // disarmed values (0 = off)
}

// ---------------------------------------------------------------- whole pipeline
TEST(flight_core_arms_flies_and_failsafes) {
    FlightConfig cfg;
    FlightCore core(cfg);
    SensorInputs in;
    in.imu_ok = in.baro_ok = in.air_ok = in.baro_fresh = true;
    in.baro.pressure_pa = 101325;
    RcSample rc;
    rc.ch[2] = 1000;  // throttle low
    rc.ch[4] = 1000;  // arm switch low
    FlightCore::Output out;
    uint32_t t = 0;
    for (int i = 0; i < 3; ++i) core.step(in, rc, 0, t += 10, out);
    CHECK(core.state() == FlightState::Disarmed);
    CHECK(out.pulses[2] == 1000 && out.pulses[0] == 1500);

    rc.ch[4] = 2000;  // flip arm switch
    core.step(in, rc, 0, t += 10, out);
    CHECK(core.state() == FlightState::Manual);
    rc.ch[2] = 1500;  // half throttle, right roll
    rc.ch[0] = 2000;
    core.step(in, rc, 0, t += 10, out);
    CHECK(out.pulses[2] == 1500 && out.pulses[0] == 2000);

    core.step(in, rc, 1000, t += 10, out);  // RC silent for 1 s
    CHECK(core.state() == FlightState::Failsafe);
    CHECK(out.pulses[2] == 1000 && out.pulses[0] == 1500);  // throttle cut, neutral
    bool logged = false;
    for (int i = 0; i < out.change_count; ++i) logged = logged || out.changes[i].to == FlightState::Failsafe;
    CHECK(logged);
}

// The switch goes down while RC is lost: the vehicle must not come back armed.
TEST(flight_core_arm_switch_works_after_a_dropout) {
    FlightConfig cfg;
    FlightCore core(cfg);
    SensorInputs in;
    in.imu_ok = in.baro_ok = in.air_ok = in.baro_fresh = true;
    in.baro.pressure_pa = 101325;
    RcSample rc;
    rc.ch[2] = 1000;
    rc.ch[4] = 1000;
    FlightCore::Output out;
    core.step(in, rc, 0, 10, out);
    rc.ch[4] = 2000;
    core.step(in, rc, 0, 20, out);
    CHECK(core.state() == FlightState::Manual);
    core.step(in, rc, 1000, 1020, out);
    CHECK(core.state() == FlightState::Failsafe);
    rc.ch[4] = 1000;  // switch down, but the throttle stick was left up
    rc.ch[2] = 1600;
    core.step(in, rc, 0, 1030, out);
    CHECK(core.state() == FlightState::Manual);  // no disarm with the throttle up
    rc.ch[2] = 1000;
    core.step(in, rc, 0, 1040, out);
    CHECK(core.state() == FlightState::Disarmed);
    CHECK(out.pulses[2] == 1000 && out.pulses[0] == 1500);
}

TEST(flight_core_refuses_arm_without_required_sensors) {
    FlightConfig cfg;
    FlightCore core(cfg);
    SensorInputs in;
    in.imu_ok = in.baro_ok = true;  // airspeed missing, and it's required by default
    RcSample rc;
    rc.ch[2] = 1000;
    rc.ch[4] = 1000;
    FlightCore::Output out;
    core.step(in, rc, 0, 10, out);
    rc.ch[4] = 2000;
    core.step(in, rc, 0, 20, out);
    CHECK(core.state() == FlightState::Preflight);
}

// ---------------------------------------------------------------- console + telemetry
TEST(console_set_records_the_change_in_the_log) {
    ParamRegistry params;
    int32_t osr = 4096;
    params.add_int("baro.osr", &osr, 256, 4096, "osr", kParamRestartDevice);
    Console console({"test", "cpp", "1"}, params, nullptr, 0);
    fake::Log log;
    for (const char* c = "set baro.osr 1024\n"; *c; ++c) console.feed(*c, 500, log);
    CHECK(osr == 1024);
    CHECK(log.contains("#cmd,500,set baro.osr 1024"));
    CHECK(log.contains("#param_set,500,baro.osr,1024"));
    CHECK(log.contains("restart"));
    char line[] = "set baro.osr 3";
    console.execute(line, 600, log);
    CHECK(log.contains("#error,set baro.osr: out of range"));
    char bad[] = "frobnicate";
    console.execute(bad, 700, log);
    CHECK(log.contains("#error,unknown command"));
}

TEST(telemetry_param_set_over_mavlink) {
    fake::Uart uart;
    RadioConfig rcfg;
    MavlinkRadio radio(uart, rcfg);
    ParamRegistry params;
    float kp = 0.8f;
    params.add_float("stab.roll_kp", &kp, 0, 10, "P");
    TelemetryConfig tcfg;
    Telemetry tel(radio, params, tcfg);
    radio.set_listener(&tel);

    mavlink_message_t msg;
    char id[16] = "stab.roll_kp";  // MAVLink reads exactly 16 bytes
    mavlink_msg_param_set_pack(255, 190, &msg, 1, 1, id, 1.5f, MAV_PARAM_TYPE_REAL32);
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uart.feed(buf, mavlink_msg_to_send_buffer(buf, &msg));
    radio.poll(0);
    CHECK_NEAR(kp, 1.5, 1e-6);

    // The reply is a PARAM_VALUE with the new value.
    mavlink_message_t reply;
    mavlink_status_t status{};
    bool got = false;
    for (uint8_t b : uart.tx) {
        if (mavlink_parse_char(MAVLINK_COMM_1, b, &reply, &status) && reply.msgid == MAVLINK_MSG_ID_PARAM_VALUE) {
            got = std::fabs(mavlink_msg_param_value_get_param_value(&reply) - 1.5f) < 1e-6f;
        }
    }
    CHECK(got);
}

TEST(health_report_rate) {
    struct Dummy : Sensor<BaroSample> {
        Dummy() : Sensor("baro") {}
        void begin(uint32_t) override {}
        void poll(uint32_t now) override {
            BaroSample s;
            s.t_ms = now;
            publish(s);
        }
    } d;
    Device* devs[] = {&d};
    HealthReporter rep;
    fake::Log log;
    rep.report(devs, 1, 1000, log);
    for (uint32_t t = 1001; t <= 2000; t += 10) d.poll(t);  // 100 samples in 1 s
    rep.report(devs, 1, 2000, log);
    CHECK(log.contains("health,2000,baro,ok,100,0,100.0"));
}
