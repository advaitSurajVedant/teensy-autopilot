//! Health of one device, the same for every driver.
//!
//! ```text
//! Off --begin()--> Starting --first good sample--> Ok <--> Stale (no sample for a while)
//!                      \--- repeated errors ---> Fault
//! ```

use super::time::elapsed;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum HealthState {
    #[default]
    Off,
    Starting,
    Ok,
    Stale,
    Fault,
}

impl HealthState {
    pub fn as_str(self) -> &'static str {
        match self {
            HealthState::Off => "off",
            HealthState::Starting => "starting",
            HealthState::Ok => "ok",
            HealthState::Stale => "stale",
            HealthState::Fault => "fault",
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Health {
    state: HealthState,
    ok_count: u32,
    error_count: u32,
    consecutive_errors: u32,
    last_ok_ms: u32,
    started_ms: u32,
}

impl Health {
    pub fn starting(&mut self, now: u32) {
        self.state = HealthState::Starting;
        self.started_ms = now;
    }

    pub fn sample_ok(&mut self, now: u32) {
        self.state = HealthState::Ok;
        self.last_ok_ms = now;
        self.ok_count = self.ok_count.wrapping_add(1);
        self.consecutive_errors = 0;
    }

    /// Counts an error. Returns true once `max_consecutive` errors happened in a
    /// row: the driver should restart the device.
    pub fn error(&mut self, max_consecutive: u32) -> bool {
        self.error_count = self.error_count.wrapping_add(1);
        self.consecutive_errors += 1;
        if self.consecutive_errors >= max_consecutive {
            self.state = HealthState::Fault;
            return true;
        }
        false
    }

    pub fn fault(&mut self) {
        self.state = HealthState::Fault;
        self.error_count = self.error_count.wrapping_add(1);
    }

    /// Called once per cycle by the device's owner.
    pub fn update(&mut self, now: u32, stale_after_ms: u32) {
        if self.state == HealthState::Ok && elapsed(now, self.last_ok_ms) > stale_after_ms {
            self.state = HealthState::Stale;
        }
    }

    pub fn ok(&self) -> bool {
        self.state == HealthState::Ok
    }
    pub fn state(&self) -> HealthState {
        self.state
    }
    pub fn ok_count(&self) -> u32 {
        self.ok_count
    }
    pub fn error_count(&self) -> u32 {
        self.error_count
    }
    pub fn last_ok_ms(&self) -> u32 {
        self.last_ok_ms
    }
    pub fn started_ms(&self) -> u32 {
        self.started_ms
    }
}
