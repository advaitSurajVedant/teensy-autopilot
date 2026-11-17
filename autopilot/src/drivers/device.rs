//! What every driver has in common.

use crate::core::{Health, LogLine};
use crate::messages::Sample;

/// The object-safe part of a driver, used for health reports, schema lines and
/// logging without knowing the driver's type. Each driver additionally has its own
/// `begin(&mut self, bus, config, now)` and `poll(...)`, generic over its bus.
pub trait DeviceInfo {
    fn name(&self) -> &'static str;
    fn health(&self) -> &Health;
    fn health_mut(&mut self) -> &mut Health;
    /// `(stream, fields)` for the `#schema` line, if the device logs samples.
    fn log_schema(&self) -> Option<(&'static str, &'static str)> {
        None
    }
    /// The next log line, if a sample arrived since the last call.
    fn take_log_line(&mut self) -> Option<LogLine> {
        None
    }
    /// No sample for this long turns health from Ok to Stale.
    fn stale_after_ms(&self) -> u32 {
        500
    }
    fn update_health(&mut self, now: u32) {
        let stale = self.stale_after_ms();
        self.health_mut().update(now, stale);
    }
}

/// Holds a driver's latest sample, its "new" flag and the pending log line.
#[derive(Default)]
pub struct Slot<T: Sample> {
    latest: T,
    log_sample: T,
    fresh: bool,
    log_pending: bool,
}

impl<T: Sample> Slot<T> {
    /// A valid sample: becomes `latest`, gets logged, health goes Ok.
    pub fn publish(&mut self, sample: T, t_ms: u32, health: &mut Health) {
        self.latest = sample;
        self.log_sample = sample;
        self.fresh = true;
        self.log_pending = true;
        health.sample_ok(t_ms);
    }

    /// A reading worth logging but not using (e.g. "no target in range").
    pub fn publish_invalid(&mut self, sample: T) {
        self.log_sample = sample;
        self.log_pending = true;
    }

    pub fn latest(&self) -> &T {
        &self.latest
    }

    /// Returns the sample once, when it is new.
    pub fn take(&mut self) -> Option<T> {
        if self.fresh {
            self.fresh = false;
            Some(self.latest)
        } else {
            None
        }
    }

    pub fn take_log_line(&mut self) -> Option<LogLine> {
        if self.log_pending {
            self.log_pending = false;
            Some(self.log_sample.log())
        } else {
            None
        }
    }
}

/// Implements [`DeviceInfo`] for a driver with `health: Health` and `slot: Slot<T>` fields.
#[macro_export]
macro_rules! sensor_device_info {
    ($ty:ty, $name:literal, $sample:ty, $stale_ms:expr) => {
        impl $crate::drivers::DeviceInfo for $ty {
            fn name(&self) -> &'static str {
                $name
            }
            fn health(&self) -> &$crate::core::Health {
                &self.health
            }
            fn health_mut(&mut self) -> &mut $crate::core::Health {
                &mut self.health
            }
            fn log_schema(&self) -> Option<(&'static str, &'static str)> {
                Some((
                    <$sample as $crate::messages::Sample>::STREAM,
                    <$sample as $crate::messages::Sample>::FIELDS,
                ))
            }
            fn take_log_line(&mut self) -> Option<$crate::core::LogLine> {
                self.slot.take_log_line()
            }
            fn stale_after_ms(&self) -> u32 {
                $stale_ms
            }
        }
    };
}

/// A UART as seen by the GPS and radio drivers.
pub trait ByteStream {
    fn set_baud(&mut self, baud: u32);
    fn read_byte(&mut self) -> Option<u8>;
    /// Writes as much as fits; returns bytes accepted.
    fn write(&mut self, data: &[u8]) -> usize;
    /// Bytes that can be written without blocking.
    fn write_space(&self) -> usize;
}
