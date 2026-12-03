//! MAVLink telemetry and ground-station handling (same behaviour as C++):
//! periodic HEARTBEAT, SYS_STATUS, ATTITUDE, GLOBAL_POSITION_INT, VFR_HUD,
//! GPS_RAW_INT; the parameter protocol (so a ground station sees the same
//! parameters as the console); ARM/DISARM commands become state-machine requests.

use crate::core::params::{ParamKind, Params};
use crate::core::{Duration, Instant, Periodic};
use crate::drivers::radio::mavlink::{self, id, Frame};
use crate::drivers::radio::Radio;
use crate::drivers::ByteStream;
use crate::messages::{ControlStatus, VehicleState};
use crate::modes::Event;

#[derive(Clone, Copy, Debug)]
pub struct TelemetryConfig {
    pub attitude_hz: i32,
    pub position_hz: i32,
    pub hud_hz: i32,
    pub gps_raw_hz: i32,
    pub params_per_s: i32,
}
impl Default for TelemetryConfig {
    fn default() -> Self {
        Self {
            attitude_hz: 10,
            position_hz: 5,
            hud_hz: 5,
            gps_raw_hz: 2,
            params_per_s: 10,
        }
    }
}
crate::impl_params!(TelemetryConfig {
    attitude_hz: Int "tel.att_hz" [0, 50] LIVE "ATTITUDE rate",
    position_hz: Int "tel.pos_hz" [0, 20] LIVE "GLOBAL_POSITION_INT rate",
    hud_hz: Int "tel.hud_hz" [0, 20] LIVE "VFR_HUD rate",
    gps_raw_hz: Int "tel.gps_hz" [0, 10] LIVE "GPS_RAW_INT rate",
});

pub struct Telemetry {
    heartbeat: Periodic,
    sys_status: Periodic,
    attitude: Periodic,
    position: Periodic,
    hud: Periodic,
    gps_raw: Periodic,
    param_stream: Periodic,
    next_param: Option<usize>,
}

impl Default for Telemetry {
    fn default() -> Self {
        Self {
            heartbeat: Periodic::new(Duration::from_secs(1)),
            sys_status: Periodic::new(Duration::from_secs(1)),
            attitude: Periodic::every_hz(10),
            position: Periodic::every_hz(5),
            hud: Periodic::every_hz(5),
            gps_raw: Periodic::every_hz(2),
            param_stream: Periodic::every_hz(10),
            next_param: None,
        }
    }
}

impl Telemetry {
    fn send_param<U: ByteStream>(
        radio: &mut Radio,
        uart: &mut U,
        params: &dyn Params,
        index: usize,
    ) {
        if index >= params.count() {
            return;
        }
        let info = params.info(index);
        let kind = if info.kind == ParamKind::Float {
            mavlink::MAV_PARAM_TYPE_REAL32
        } else {
            mavlink::MAV_PARAM_TYPE_INT32
        };
        let w = mavlink::param_value(
            info.name,
            params.get(index),
            kind,
            params.count() as u16,
            index as u16,
        );
        radio.send(uart, id::PARAM_VALUE, w.as_slice());
    }

    /// Handles a received frame. Returns an event request for the state machine, if any.
    pub fn on_frame<U: ByteStream>(
        &mut self,
        f: &Frame,
        radio: &mut Radio,
        uart: &mut U,
        params: &mut dyn Params,
    ) -> Option<Event> {
        let me = radio.system_id();
        match f.msgid {
            id::PARAM_REQUEST_LIST
                if mavlink::decode_param_request_list_target(&f.payload) == me =>
            {
                self.next_param = Some(0);
            }
            id::PARAM_REQUEST_READ => {
                let r = mavlink::decode_param_request_read(&f.payload);
                if r.target_system == me {
                    let index = if r.index >= 0 {
                        Some(r.index as usize)
                    } else {
                        params.index_of(&r.id)
                    };
                    if let Some(i) = index {
                        Self::send_param(radio, uart, params, i);
                    }
                }
            }
            id::PARAM_SET => {
                let s = mavlink::decode_param_set(&f.payload);
                if s.target_system == me {
                    params.set(&s.id, s.value);
                    if let Some(i) = params.index_of(&s.id) {
                        Self::send_param(radio, uart, params, i); // reply with the value in effect
                    }
                }
            }
            id::COMMAND_LONG => {
                let c = mavlink::decode_command_long(&f.payload);
                if c.target_system == me {
                    let (result, event) = if c.command == mavlink::MAV_CMD_COMPONENT_ARM_DISARM {
                        let e = if c.param1 > 0.5 {
                            Event::ArmRequest
                        } else {
                            Event::DisarmRequest
                        };
                        (mavlink::MAV_RESULT_ACCEPTED, Some(e)) // accepted for evaluation; guards may refuse
                    } else {
                        (mavlink::MAV_RESULT_UNSUPPORTED, None)
                    };
                    let ack = mavlink::command_ack(c.command, result, f.sysid, f.compid);
                    radio.send(uart, id::COMMAND_ACK, ack.as_slice());
                    return event;
                }
            }
            _ => {}
        }
        None
    }

    #[allow(clippy::too_many_arguments)]
    pub fn tick<U: ByteStream>(
        &mut self,
        now: Instant,
        cfg: &TelemetryConfig,
        radio: &mut Radio,
        uart: &mut U,
        params: &dyn Params,
        s: &VehicleState,
        c: &ControlStatus,
        sensors_healthy: u32,
    ) {
        use mavlink::*;
        self.attitude.set_period(Duration::from_hz(cfg.attitude_hz));
        self.position.set_period(Duration::from_hz(cfg.position_hz));
        self.hud.set_period(Duration::from_hz(cfg.hud_hz));
        self.gps_raw.set_period(Duration::from_hz(cfg.gps_raw_hz));
        self.param_stream
            .set_period(Duration::from_hz(cfg.params_per_s));

        if self.heartbeat.ready(now) {
            let base = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                | if c.armed {
                    MAV_MODE_FLAG_SAFETY_ARMED
                } else {
                    0
                };
            let status = if c.armed {
                MAV_STATE_ACTIVE
            } else {
                MAV_STATE_STANDBY
            };
            let w = heartbeat(
                c.state as u32,
                MAV_TYPE_FIXED_WING,
                MAV_AUTOPILOT_GENERIC,
                base,
                status,
            );
            radio.send(uart, id::HEARTBEAT, w.as_slice());
        }
        if self.sys_status.ready(now) {
            let sensors = SENSOR_3D_GYRO
                | SENSOR_ABSOLUTE_PRESSURE
                | SENSOR_DIFFERENTIAL_PRESSURE
                | SENSOR_GPS
                | SENSOR_RC_RECEIVER;
            let w = sys_status(
                sensors,
                sensors,
                sensors_healthy & sensors,
                (c.loop_us / 10) as u16,
                u16::MAX,
                -1,
                -1,
            );
            radio.send(uart, id::SYS_STATUS, w.as_slice());
        }
        if self.attitude.ready(now) && s.attitude_valid {
            let w = attitude(now.as_ms_u32(), s.roll, s.pitch, s.yaw, s.p, s.q, s.r);
            radio.send(uart, id::ATTITUDE, w.as_slice());
        }
        if self.position.ready(now) && s.gps_valid {
            let hdg = (s.course_deg + 360.0) % 360.0;
            let w = global_position_int(
                now.as_ms_u32(),
                (s.lat_deg * 1e7) as i32,
                (s.lon_deg * 1e7) as i32,
                (s.gps_alt_m * 1000.0) as i32,
                (s.alt_m * 1000.0) as i32,
                (hdg * 100.0) as u16,
            );
            radio.send(uart, id::GLOBAL_POSITION_INT, w.as_slice());
        }
        if self.hud.ready(now) {
            let heading = ((s.yaw.to_degrees() + 360.0) % 360.0) as i16;
            let w = vfr_hud(
                s.airspeed_mps,
                s.groundspeed_mps,
                heading,
                (c.cmd.throttle * 100.0) as u16,
                s.alt_m,
                0.0,
            );
            radio.send(uart, id::VFR_HUD, w.as_slice());
        }
        if self.gps_raw.ready(now) {
            let fix = if s.gps_valid {
                GPS_FIX_TYPE_3D_FIX
            } else {
                GPS_FIX_TYPE_NO_FIX
            };
            let w = gps_raw_int(
                now.as_us(),
                fix,
                (s.lat_deg * 1e7) as i32,
                (s.lon_deg * 1e7) as i32,
                (s.gps_alt_m * 1000.0) as i32,
                (s.groundspeed_mps * 100.0) as u16,
                (s.course_deg * 100.0) as u16,
                255,
            );
            radio.send(uart, id::GPS_RAW_INT, w.as_slice());
        }
        if let Some(i) = self.next_param {
            if self.param_stream.ready(now) {
                Self::send_param(radio, uart, params, i);
                self.next_param = (i + 1 < params.count()).then_some(i + 1);
            }
        }
    }
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
