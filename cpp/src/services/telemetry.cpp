#include "services/telemetry.h"

#include <cmath>
#include <cstring>

namespace ap {

namespace {
uint32_t period_ms(int32_t hz) { return hz > 0 ? 1000u / static_cast<uint32_t>(hz) : 0u; }
constexpr float kRadToDeg = 57.29578f;
}  // namespace

void Telemetry::register_params(ParamRegistry& params) {
    params.add_int("tel.att_hz", &config_.attitude_hz, 0, 50, "ATTITUDE rate");
    params.add_int("tel.pos_hz", &config_.position_hz, 0, 20, "GLOBAL_POSITION_INT rate");
    params.add_int("tel.hud_hz", &config_.hud_hz, 0, 20, "VFR_HUD rate");
    params.add_int("tel.gps_hz", &config_.gps_raw_hz, 0, 10, "GPS_RAW_INT rate");
}

void Telemetry::send_param(int index) {
    if (index < 0 || static_cast<size_t>(index) >= params_.count()) return;
    const Param& p = params_.at(static_cast<size_t>(index));
    // MAVLink copies exactly 16 bytes from param_id, so pass a zero-padded copy.
    char id[Param::kMaxName] = {};
    memcpy(id, p.name, strnlen(p.name, sizeof(id)));
    mavlink_message_t msg;
    mavlink_msg_param_value_pack(radio_.system_id(), radio_.component_id(), &msg, id, p.get(),
                                 p.type == ParamType::Float ? MAV_PARAM_TYPE_REAL32 : MAV_PARAM_TYPE_INT32,
                                 static_cast<uint16_t>(params_.count()), static_cast<uint16_t>(index));
    radio_.send(msg);
}

void Telemetry::on_mavlink(const mavlink_message_t& msg, uint32_t /*now_ms*/) {
    const uint8_t me = radio_.system_id();
    switch (msg.msgid) {
        case MAVLINK_MSG_ID_PARAM_REQUEST_LIST:
        {
            mavlink_param_request_list_t req;
            mavlink_msg_param_request_list_decode(&msg, &req);
            if (req.target_system == me) next_param_ = 0;
            break;
        }

        case MAVLINK_MSG_ID_PARAM_REQUEST_READ: {
            mavlink_param_request_read_t req;
            mavlink_msg_param_request_read_decode(&msg, &req);
            if (req.target_system != me) break;
            char id[17] = {};
            memcpy(id, req.param_id, 16);
            send_param(req.param_index >= 0 ? req.param_index : params_.index_of(id));
            break;
        }

        case MAVLINK_MSG_ID_PARAM_SET: {
            mavlink_param_set_t set;
            mavlink_msg_param_set_decode(&msg, &set);
            if (set.target_system != me) break;
            char id[17] = {};
            memcpy(id, set.param_id, 16);
            params_.set(id, set.param_value);
            send_param(params_.index_of(id));  // reply with the value now in effect
            break;
        }

        case MAVLINK_MSG_ID_COMMAND_LONG: {
            mavlink_command_long_t cmd;
            mavlink_msg_command_long_decode(&msg, &cmd);
            if (cmd.target_system != me) break;
            uint8_t result = MAV_RESULT_UNSUPPORTED;
            if (cmd.command == MAV_CMD_COMPONENT_ARM_DISARM && request_ != nullptr) {
                request_(request_context_, cmd.param1 > 0.5f ? Event::ArmRequest : Event::DisarmRequest);
                result = MAV_RESULT_ACCEPTED;  // accepted for evaluation; guards may still refuse
            }
            mavlink_message_t ack;
            mavlink_msg_command_ack_pack(me, radio_.component_id(), &ack, cmd.command, result, 0, 0, msg.sysid,
                                         msg.compid);
            radio_.send(ack);
            break;
        }

        default:
            break;
    }
}

void Telemetry::tick(uint32_t now_ms, const VehicleState& s, const ControlStatus& c, uint32_t sensors_healthy) {
    const uint8_t sys = radio_.system_id();
    const uint8_t comp = radio_.component_id();
    mavlink_message_t msg;

    attitude_.set_period(period_ms(config_.attitude_hz));
    position_.set_period(period_ms(config_.position_hz));
    hud_.set_period(period_ms(config_.hud_hz));
    gps_raw_.set_period(period_ms(config_.gps_raw_hz));
    param_stream_.set_period(period_ms(config_.params_per_s));

    if (heartbeat_.ready(now_ms)) {
        const uint8_t base = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (c.armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0);
        const uint8_t status = c.armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY;
        mavlink_msg_heartbeat_pack(sys, comp, &msg, MAV_TYPE_FIXED_WING, MAV_AUTOPILOT_GENERIC, base, c.state, status);
        radio_.send(msg);
    }
    if (sys_status_.ready(now_ms)) {
        const uint32_t sensors = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE |
                                 MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE | MAV_SYS_STATUS_SENSOR_GPS |
                                 MAV_SYS_STATUS_SENSOR_RC_RECEIVER;
        const uint16_t load = static_cast<uint16_t>(c.loop_us / 10);  // % * 10 of a 10 ms loop
        mavlink_msg_sys_status_pack(sys, comp, &msg, sensors, sensors, sensors_healthy & sensors, load, UINT16_MAX,
                                    -1, -1, 0, 0, 0, 0, 0, 0, 0, 0, 0);
        radio_.send(msg);
    }
    if (attitude_.ready(now_ms) && s.attitude_valid) {
        mavlink_msg_attitude_pack(sys, comp, &msg, now_ms, s.roll, s.pitch, s.yaw, s.p, s.q, s.r);
        radio_.send(msg);
    }
    if (position_.ready(now_ms) && s.gps_valid) {
        const float hdg = fmodf(s.course_deg + 360.0f, 360.0f);
        mavlink_msg_global_position_int_pack(sys, comp, &msg, now_ms, static_cast<int32_t>(s.lat_deg * 1e7),
                                             static_cast<int32_t>(s.lon_deg * 1e7),
                                             static_cast<int32_t>(s.gps_alt_m * 1000), static_cast<int32_t>(s.alt_m * 1000),
                                             0, 0, 0, static_cast<uint16_t>(hdg * 100));
        radio_.send(msg);
    }
    if (hud_.ready(now_ms)) {
        const int16_t heading = static_cast<int16_t>(fmodf(s.yaw * kRadToDeg + 360.0f, 360.0f));
        mavlink_msg_vfr_hud_pack(sys, comp, &msg, s.airspeed_mps, s.groundspeed_mps, heading,
                                 static_cast<uint16_t>(c.out.throttle * 100), s.alt_m, 0);
        radio_.send(msg);
    }
    if (gps_raw_.ready(now_ms)) {
        mavlink_msg_gps_raw_int_pack(sys, comp, &msg, static_cast<uint64_t>(now_ms) * 1000,
                                     s.gps_valid ? GPS_FIX_TYPE_3D_FIX : GPS_FIX_TYPE_NO_FIX,
                                     static_cast<int32_t>(s.lat_deg * 1e7), static_cast<int32_t>(s.lon_deg * 1e7),
                                     static_cast<int32_t>(s.gps_alt_m * 1000), UINT16_MAX, UINT16_MAX,
                                     static_cast<uint16_t>(s.groundspeed_mps * 100),
                                     static_cast<uint16_t>(s.course_deg * 100), 255, 0, 0, 0, 0, 0, 0);
        radio_.send(msg);
    }
    if (next_param_ >= 0 && param_stream_.ready(now_ms)) {
        send_param(next_param_++);
        if (static_cast<size_t>(next_param_) >= params_.count()) next_param_ = -1;
    }
}

}  // namespace ap
