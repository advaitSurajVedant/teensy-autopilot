//! What every driver has in common.

use crate::core::{Duration, Health, Instant, LogLine};
use crate::messages::Sample;

/// What every driver has, whatever its bus: name, health, log lines. Used for
/// health reports, schema lines and logging without knowing the driver's type.
/// I2C drivers also implement [`super::i2c::I2cDriver`]; UART drivers have their
/// own `begin(uart, now)` / `poll(uart, now)`.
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
    fn stale_after(&self) -> Duration {
        Duration::from_ms(500)
    }
    fn update_health(&mut self, now: Instant) {
        let stale = self.stale_after();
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
    pub fn publish(&mut self, sample: T, t: Instant, health: &mut Health) {
        self.latest = sample;
        self.log_sample = sample;
        self.fresh = true;
        self.log_pending = true;
        health.sample_ok(t);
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
    ($ty:ty, $name:literal, $sample:ty, $stale_ms:expr $(; $($gen:ident),+)?) => {
        impl$(<$($gen),+>)? $crate::drivers::DeviceInfo for $ty {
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
            fn stale_after(&self) -> $crate::core::Duration {
                $crate::core::Duration::from_ms($stale_ms)
            }
        }
    };
}

/// Traffic counters of a serial port (the `uart` log stream).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PortStats {
    pub rx_bytes: u32,
    pub tx_bytes: u32,
    /// Bytes lost because a receive buffer was full.
    pub rx_overruns: u32,
    /// Framing / parity / noise errors.
    pub rx_errors: u32,
    /// Bytes not sent because the transmit buffer was full.
    pub tx_dropped: u32,
}

impl PortStats {
    pub const STREAM: &'static str = "uart";
    pub const FIELDS: &'static str = "port,rx_bytes,tx_bytes,rx_overruns,rx_errors,tx_dropped";

    pub fn log(&self, port: &str, t: crate::core::Instant) -> LogLine {
        let mut l = LogLine::start(Self::STREAM, t);
        l.s(port)
            .u(self.rx_bytes)
            .u(self.tx_bytes)
            .u(self.rx_overruns)
            .u(self.rx_errors)
            .u(self.tx_dropped);
        l
    }
}

/// A UART as seen by the GPS and radio drivers.
pub trait ByteStream {
    /// Counters since start (ports that don't count return zeros).
    fn stats(&self) -> PortStats {
        PortStats::default()
    }
    fn set_baud(&mut self, baud: u32);
    fn read_byte(&mut self) -> Option<u8>;
    /// Writes as much as fits; returns bytes accepted.
    fn write(&mut self, data: &[u8]) -> usize;
    /// Bytes that can be written without blocking.
    fn write_space(&self) -> usize;
}

/// Lets a driver take a borrowed port too (e.g. `&mut dyn ByteStream` in on_board tests).
impl<T: ByteStream + ?Sized> ByteStream for &mut T {
    fn stats(&self) -> PortStats {
        (**self).stats()
    }
    fn set_baud(&mut self, baud: u32) {
        (**self).set_baud(baud)
    }
    fn read_byte(&mut self) -> Option<u8> {
        (**self).read_byte()
    }
    fn write(&mut self, data: &[u8]) -> usize {
        (**self).write(data)
    }
    fn write_space(&self) -> usize {
        (**self).write_space()
    }
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
