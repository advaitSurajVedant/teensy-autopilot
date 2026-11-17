//! Turns this cycle's inputs into state-machine events (same rules as C++):
//! edges for boot, sensors ready/lost, RC lost/restored and arm-switch flips;
//! the mode switch is sent every cycle. The arm switch must be *moved* to arm.

use super::{Conditions, Event};
use crate::messages::{RcSample, RC_CHANNELS};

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
    /// None = position unknown (must be seen low before it can arm)
    arm_switch_high: Option<bool>,
    pending: Events,
}

impl EventDetector {
    /// Queue an external request (console, ground station).
    pub fn request(&mut self, e: Event) {
        let _ = self.pending.push(e);
    }

    pub fn update(
        &mut self,
        cfg: &RcMapConfig,
        rc: &RcSample,
        rc_age_ms: u32,
        sensors_ready: bool,
        attitude_ok: bool,
    ) -> (Conditions, Events) {
        let mut events = Events::new();
        let mut emit = |e| {
            let _ = events.push(e);
        };
        let rc_ok = rc_age_ms <= cfg.timeout_ms as u32;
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
                self.arm_switch_high = None;
            }
        }
        if rc_ok {
            let arm = channel(rc, cfg.arm_ch) as i32;
            if arm <= cfg.switch_low_us {
                if self.arm_switch_high == Some(true) {
                    emit(Event::DisarmRequest);
                }
                self.arm_switch_high = Some(false);
            } else if arm >= cfg.switch_high_us {
                if self.arm_switch_high == Some(false) {
                    emit(Event::ArmRequest);
                }
                // Already up when first seen: stays unknown until flipped down.
                if self.arm_switch_high.is_some() {
                    self.arm_switch_high = Some(true);
                }
            }
            let mode = channel(rc, cfg.mode_ch);
            emit(if mode >= 1500 {
                Event::SelectStabilize
            } else {
                Event::SelectManual
            });
        }
        for e in self.pending.iter() {
            emit(*e);
        }
        self.pending.clear();
        (c, events)
    }
}
