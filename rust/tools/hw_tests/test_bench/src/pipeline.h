// Rough flight software on the test bench (V0), no outputs:
//
//   XR1 B (RC channels) -------------------------.
//   sensors: IMU, baro, airspeed, GPS --> state estimate --> controller (manual / stabilize / failsafe)
//            (C++ drivers)                (AhrsEstimator)
//
// The estimator and controllers are the C++ branch's (codex/cpp-hardware-comparison),
// unchanged. Controller choice: SB (ch6) up = MANUAL, mid/down = STABILIZE; no fresh RC
// = FAILSAFE. Nothing here drives a motor or servo: the controller's output is only
// reported to the PC ("ctrl" stream) so you can see your sticks go through it.
#pragma once

#include <Arduino.h>

#include "algorithms/controller.h"
#include "algorithms/estimator.h"
#include "core/params.h"
#include "messages/samples.h"
#include "messages/vehicle.h"
#include "radio_lab.h"
#include "services/health_report.h"
#include "services/log_output.h"

namespace pl {
using namespace ap;

constexpr uint32_t kLoopMs = 10;   // 100 Hz, like the flight firmware
constexpr uint32_t kLogMs = 50;    // 20 Hz to the PC
constexpr uint32_t kRcFreshMs = 500;

struct Pipeline {
    AhrsEstimatorConfig estConfig;
    AhrsEstimator estimator{estConfig};
    StabilizeConfig stabConfig;
    StabilizeController stabilize{stabConfig};
    ManualController manual;
    FailsafeController failsafe;
    StickMapConfig sticks;

    VehicleState state;
    PilotInput pilot;
    ControlOutput command;
    const char* mode = "FAILSAFE";
    Controller* active = &failsafe;
    bool rcOk = false;
    uint32_t lastStep = 0, lastLog = 0, loopUs = 0, lastBaroT = 0;

    void registerParams(ParamRegistry& params) {
        estimator.register_params(params);
        stabilize.register_params(params);
    }

    static void schema(LogOutput& out) {
        write_schema(out, VehicleState::kStream, VehicleState::kFields);
        write_schema(out, "ctrl",
                     "mode,rc_ok,pilot_roll,pilot_pitch,pilot_yaw,pilot_thr,cmd_roll,cmd_pitch,cmd_yaw,cmd_thr,"
                     "loop_us");
    }

    template <class Imu, class Baro, class Air, class Range, class Gps>
    void step(Imu& imu, Baro& baro, Air& air, Range& range, Gps& gps, LogOutput& out, bool logging) {
        const uint32_t now = millis();
        if (lastStep && now - lastStep < kLoopMs) return;
        const float dt = lastStep ? (now - lastStep) / 1000.0f : kLoopMs / 1000.0f;
        lastStep = now;
        const uint32_t t0 = micros();

        // 1. sensors -> SensorInputs
        SensorInputs in;
        in.imu = imu.latest();
        in.imu_ok = imu.health().ok();
        in.baro = baro.latest();
        in.baro_ok = baro.health().ok();
        in.baro_fresh = in.baro.t_ms != lastBaroT;
        lastBaroT = in.baro.t_ms;
        in.air = air.latest();
        in.air_ok = air.health().ok();
        in.range = range.latest();
        in.range_ok = range.health().ok();
        in.gps = gps.latest();
        in.gps_ok = gps.health().ok();

        // 2. state estimate
        estimator.update(in, now, state);

        // 3. RC from XR1 B -> pilot input
        rcOk = rl::bAt && now - rl::bAt <= kRcFreshMs;
        uint16_t ch[8];
        for (int i = 0; i < 8; ++i) ch[i] = static_cast<uint16_t>(rl::bUs[i]);
        pilot = pilot_from_rc(ch, 8, sticks, rcOk);

        // 4. controller: SB picks it, no RC = failsafe, no attitude = manual
        const char* wantMode = !rcOk ? "FAILSAFE" : (ch[5] >= 1500 ? "STABILIZE" : "MANUAL");
        if (!strcmp(wantMode, "STABILIZE") && !state.attitude_valid) wantMode = "MANUAL";
        Controller* next = !strcmp(wantMode, "FAILSAFE") ? static_cast<Controller*>(&failsafe)
                           : !strcmp(wantMode, "STABILIZE") ? static_cast<Controller*>(&stabilize)
                                                            : static_cast<Controller*>(&manual);
        if (next != active) {
            next->reset();
            active = next;
            mode = wantMode;
            rl::fcMode = mode;  // shown on the handset screen
            LogLine l("#mode", now);
            l.s(mode);
            out.write(l);
        }
        command = active->update(state, pilot, dt);
        loopUs = micros() - t0;

        if (!logging || now - lastLog < kLogMs) return;
        lastLog = now;
        LogLine e;
        state.log(e);
        out.write(e);
        LogLine c("ctrl", now);
        c.s(mode).u(rcOk).f(pilot.roll, 3).f(pilot.pitch, 3).f(pilot.yaw, 3).f(pilot.throttle, 3)
            .f(command.roll, 3).f(command.pitch, 3).f(command.yaw, 3).f(command.throttle, 3).u(loopUs);
        out.write(c);
    }
};

}  // namespace pl
