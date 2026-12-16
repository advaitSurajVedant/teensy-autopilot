//! Turns this cycle's inputs into state-machine events (same rules as C++):
//! edges for boot, sensors ready/lost, RC lost/restored and arm-switch flips;
//! the mode switch is sent every cycle.
//!
//! Arming needs the switch to be *moved* up while RC is there. Disarming only needs
//! it to be down: it counts if it was moved while RC was lost, and a disarm refused
//! because the throttle was up is sent again once the throttle is down.

use super::{Conditions, Event};
use crate::core::{Duration, Instant};
use crate::estimation::SensorInputs;
use crate::messages::{RcSample, VehicleState, RC_CHANNELS};

/// What must be healthy before arming (sys.req_*).
#[derive(Clone, Copy, Debug)]
pub struct ArmingConfig {
    pub require_airspeed: i32,
    pub require_gps: i32,
}
impl Default for ArmingConfig {
    fn default() -> Self {
        Self {
            require_airspeed: 1,
            require_gps: 0,
        }
    }
}
crate::impl_params!(ArmingConfig {
    require_airspeed: Int "sys.req_air" [0, 1] LIVE "airspeed needed to arm",
    require_gps: Int "sys.req_gps" [0, 1] LIVE "GPS fix needed to arm",
});

/// IMU and baro always; airspeed and GPS if the config says so.
pub fn sensors_ready(cfg: &ArmingConfig, input: &SensorInputs, state: &VehicleState) -> bool {
    input.imu_ok
        && input.baro_ok
        && (cfg.require_airspeed == 0 || input.air_ok)
        && (cfg.require_gps == 0 || state.gps_valid)
}

#[derive(Clone, Copy, Debug)]
pub struct RcMapConfig {
    pub throttle_ch: i32,
    pub arm_ch: i32,
    pub mode_ch: i32,
    pub timeout_ms: i32,
    pub throttle_low_us: i32,
    pub switch_high_us: i32,
    pub switch_low_us: i32,
}
impl Default for RcMapConfig {
    fn default() -> Self {
        Self {
            throttle_ch: 3,
            arm_ch: 5,
            mode_ch: 6,
            timeout_ms: 500,
            throttle_low_us: 1100,
            switch_high_us: 1700,
            switch_low_us: 1300,
        }
    }
}

pub const MAX_EVENTS: usize = 8;
pub type Events = heapless::Vec<Event, MAX_EVENTS>;

pub fn channel(rc: &RcSample, one_based: i32) -> u16 {
    if (1..=RC_CHANNELS as i32).contains(&one_based) {
        rc.ch[one_based as usize - 1]
    } else {
        0
    }
}

#[derive(Default)]
pub struct EventDetector {
    booted: bool,
    sensors_ready: bool,
    rc_ok: bool,
    /// Where the arm switch was last seen (None = never).
    arm_switch_high: Option<bool>,
    /// The switch has been seen low since RC (re)appeared, so moving it up arms.
    can_arm: bool,
    /// The switch went down with the throttle up, so that disarm was refused.
    disarm_pending: bool,
}

impl EventDetector {
    /// This cycle's conditions and events. `rc` is the latest RC sample (None =
    /// never received); `requests` come from the console or a ground station.
    pub fn detect(
        &mut self,
        cfg: &RcMapConfig,
        rc: Option<&RcSample>,
        now: Instant,
        sensors_ready: bool,
        attitude_ok: bool,
        requests: &[Event],
    ) -> (Conditions, Events) {
        let mut events = Events::new();
        let mut emit = |e| {
            let _ = events.push(e);
        };
        let rc_ok = rc.is_some_and(|r| now - r.t <= Duration::from_ms_param(cfg.timeout_ms));
        let default_rc = RcSample::default();
        let rc = rc.unwrap_or(&default_rc);
        let c = Conditions {
            sensors_ready,
            attitude_ok,
            rc_ok,
            throttle_low: rc_ok && channel(rc, cfg.throttle_ch) as i32 <= cfg.throttle_low_us,
        };

        if !self.booted {
            self.booted = true;
            emit(Event::BootDone);
        }
        if sensors_ready != self.sensors_ready {
            self.sensors_ready = sensors_ready;
            emit(if sensors_ready {
                Event::SensorsReady
            } else {
                Event::SensorsLost
            });
        }
        if rc_ok != self.rc_ok {
            self.rc_ok = rc_ok;
            emit(if rc_ok {
                Event::RcRestored
            } else {
                Event::RcLost
            });
            if !rc_ok {
                self.can_arm = false;
            }
        }
        if rc_ok {
            let arm = channel(rc, cfg.arm_ch) as i32;
            if arm <= cfg.switch_low_us {
                let moved = self.arm_switch_high != Some(false);
                if moved || (self.disarm_pending && c.throttle_low) {
                    emit(Event::DisarmRequest);
                    self.disarm_pending = !c.throttle_low;
                }
                self.arm_switch_high = Some(false);
                self.can_arm = true;
            } else if arm >= cfg.switch_high_us {
                if self.can_arm && self.arm_switch_high == Some(false) {
                    emit(Event::ArmRequest);
                }
                self.arm_switch_high = Some(true);
                self.disarm_pending = false;
            }
            let mode = channel(rc, cfg.mode_ch);
            emit(if mode >= 1500 {
                Event::SelectStabilize
            } else {
                Event::SelectManual
            });
        }
        for e in requests {
            emit(*e);
        }
        (c, events)
    }
}
