// MAVLink telemetry and ground-station handling, on top of MavlinkRadio.
//
// Sends HEARTBEAT, SYS_STATUS, ATTITUDE, GLOBAL_POSITION_INT, VFR_HUD and
// GPS_RAW_INT at configurable rates (the ELRS downlink is only ~2.4 kB/s; the
// defaults use about 1 kB/s). Answers the parameter protocol so a ground
// station (QGroundControl / Mission Planner) can list and change the same
// parameters as the USB console, and turns ARM/DISARM commands into
// state-machine requests (the state machine still applies its guards).
#pragma once

#include <cstdint>

#include "core/params.h"
#include "core/time.h"
#include "drivers/radio/mavlink_radio.h"
#include "messages/vehicle.h"
#include "state_machine/state_machine.h"

namespace ap {

struct TelemetryConfig {
    int32_t attitude_hz = 10;
    int32_t position_hz = 5;
    int32_t hud_hz = 5;
    int32_t gps_raw_hz = 2;
    int32_t params_per_s = 10;  // PARAM_VALUE stream rate during a full list
};

class Telemetry : public MavlinkListener {
public:
    // `request` forwards arm/disarm to the control task.
    using EventRequest = void (*)(void* context, Event e);

    Telemetry(MavlinkRadio& radio, ParamRegistry& params, TelemetryConfig& config)
        : radio_(radio), params_(params), config_(config) {}

    void register_params(ParamRegistry& params);
    void set_event_request(EventRequest fn, void* context) {
        request_ = fn;
        request_context_ = context;
    }

    void on_mavlink(const mavlink_message_t& msg, uint32_t now_ms) override;

    // Call often (e.g. every radio task cycle).
    void tick(uint32_t now_ms, const VehicleState& state, const ControlStatus& control, uint32_t sensors_healthy_mask);

private:
    void send_param(int index);

    MavlinkRadio& radio_;
    ParamRegistry& params_;
    TelemetryConfig& config_;
    EventRequest request_ = nullptr;
    void* request_context_ = nullptr;
    Periodic heartbeat_{1000}, sys_status_{1000}, attitude_{100}, position_{200}, hud_{200}, gps_raw_{500},
        param_stream_{100};
    int next_param_ = -1;  // >= 0 while streaming the full list
};

}  // namespace ap
