//! The data the tasks share, and the small helpers that copy it in and out.
//! Every `#[shared]` resource in `bin/flight.rs` is one of these types.

use autopilot::app::{Inputs, Output};
use autopilot::core::{Instant, LogLine};
use autopilot::estimation::SensorInputs;
use autopilot::messages::{ControlStatus, RcSample, VehicleState};
use autopilot::modes::{Event, FlightState};
use heapless::Deque;
use rtic::Mutex;

use super::logging::LogRouter;

/// What the control task last decided (read by telemetry and the console).
#[derive(Clone, Copy, Default)]
pub struct VehicleSnapshot {
    pub vehicle: VehicleState,
    pub status: ControlStatus,
    pub mode: FlightState,
}

/// Queue of arm/disarm requests from the console and ground station.
pub type EventQueue = Deque<Event, 8>;

/// Copies everything the autopilot needs for one cycle out of the shared data.
pub fn read_inputs(
    sensors: &mut impl Mutex<T = SensorInputs>,
    rc: &mut impl Mutex<T = Option<RcSample>>,
    events: &mut impl Mutex<T = EventQueue>,
) -> Inputs {
    let mut input = Inputs {
        sensors: sensors.lock(|s| {
            let copy = *s;
            s.baro_fresh = false; // consumed
            copy
        }),
        rc: rc.lock(|r| *r),
        ..Default::default()
    };
    events.lock(|q| {
        while !input.requests.is_full() {
            let Some(e) = q.pop_front() else { break };
            let _ = input.requests.push(e);
        }
    });
    input
}

/// Shares what the control task decided, and logs it.
pub fn publish(
    out: &Output,
    now: Instant,
    log_streams: bool,
    snapshot: &mut impl Mutex<T = VehicleSnapshot>,
    logs: &mut impl Mutex<T = LogRouter>,
) {
    snapshot.lock(|s| {
        *s = VehicleSnapshot {
            vehicle: out.vehicle,
            status: out.status,
            mode: out.mode,
        }
    });
    logs.lock(|logs| {
        for change in &out.changes {
            logs.push_meta(change.log(now).finish());
        }
        if log_streams {
            logs.push_data(out.vehicle.log().finish());
            logs.push_data(out.status.log(out.mode.as_str()).finish());
            let mut l = LogLine::start("pwm", now);
            for p in out.pulses {
                l.u(p as u32);
            }
            logs.push_data(l.finish());
        }
    });
}
