//! Time in microseconds. Two types, so units can't be mixed up:
//!
//! * [`Instant`]: a point in time, µs since boot (u64: never wraps).
//! * [`Duration`]: a length of time, µs.
//!
//! `Instant - Instant = Duration`, `Instant + Duration = Instant`. Nothing reads a
//! clock here: callers pass `now`, so everything can be tested without hardware.

use core::ops::{Add, AddAssign, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Instant(u64);

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Duration(u64);

impl Instant {
    pub const ZERO: Instant = Instant(0);

    pub const fn from_us(us: u64) -> Self {
        Instant(us)
    }
    pub const fn from_ms(ms: u64) -> Self {
        Instant(ms * 1000)
    }
    pub const fn as_us(self) -> u64 {
        self.0
    }
    /// Milliseconds since boot, truncated to u32 (MAVLink `time_boot_ms`).
    pub const fn as_ms_u32(self) -> u32 {
        (self.0 / 1000) as u32
    }
    /// Time from `earlier` to `self`; zero if `earlier` is later.
    pub const fn since(self, earlier: Instant) -> Duration {
        Duration(self.0.saturating_sub(earlier.0))
    }
}

impl Duration {
    pub const ZERO: Duration = Duration(0);

    pub const fn from_us(us: u64) -> Self {
        Duration(us)
    }
    pub const fn from_ms(ms: u64) -> Self {
        Duration(ms * 1000)
    }
    pub const fn from_secs(s: u64) -> Self {
        Duration(s * 1_000_000)
    }
    /// One period of `hz`; zero for `hz <= 0` (meaning "off").
    pub fn from_hz(hz: i32) -> Self {
        if hz > 0 {
            Duration(1_000_000 / hz as u64)
        } else {
            Duration::ZERO
        }
    }
    /// From a millisecond parameter (negative counts as zero).
    pub fn from_ms_param(ms: i32) -> Self {
        Duration::from_ms(ms.max(0) as u64)
    }
    pub const fn as_us(self) -> u64 {
        self.0
    }
    pub const fn as_ms(self) -> u64 {
        self.0 / 1000
    }
    pub fn as_secs_f32(self) -> f32 {
        self.0 as f32 * 1e-6
    }
    pub const fn is_zero(self) -> bool {
        self.0 == 0
    }
}

impl Add<Duration> for Instant {
    type Output = Instant;
    fn add(self, d: Duration) -> Instant {
        Instant(self.0.saturating_add(d.0))
    }
}
impl AddAssign<Duration> for Instant {
    fn add_assign(&mut self, d: Duration) {
        *self = *self + d;
    }
}
impl Sub for Instant {
    type Output = Duration;
    fn sub(self, earlier: Instant) -> Duration {
        self.since(earlier)
    }
}
impl Add for Duration {
    type Output = Duration;
    fn add(self, d: Duration) -> Duration {
        Duration(self.0.saturating_add(d.0))
    }
}

/// Fires once per period. When calls are late it skips the missed periods
/// (counting them) instead of firing in a burst. A zero period never fires.
#[derive(Debug, Default, Clone)]
pub struct Periodic {
    period: Duration,
    next: Option<Instant>,
    missed: u32,
}

impl Periodic {
    pub const fn new(period: Duration) -> Self {
        Self {
            period,
            next: None,
            missed: 0,
        }
    }

    pub fn every_hz(hz: i32) -> Self {
        Self::new(Duration::from_hz(hz))
    }

    pub fn set_period(&mut self, period: Duration) {
        self.period = period;
    }

    pub fn period(&self) -> Duration {
        self.period
    }

    pub fn missed(&self) -> u32 {
        self.missed
    }

    /// When it fires next (`now` if it hasn't started).
    pub fn next_due(&self, now: Instant) -> Instant {
        self.next.unwrap_or(now)
    }

    pub fn ready(&mut self, now: Instant) -> bool {
        if self.period.is_zero() {
            return false;
        }
        let Some(next) = self.next else {
            self.next = Some(now + self.period);
            return true;
        };
        if now < next {
            return false;
        }
        let late = (now - next).as_us() / self.period.as_us();
        self.missed += late as u32;
        self.next = Some(next + Duration::from_us((late + 1) * self.period.as_us()));
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ms(v: u64) -> Instant {
        Instant::from_ms(v)
    }

    #[test]
    fn periodic_skips_missed_periods() {
        let mut p = Periodic::new(Duration::from_ms(10));
        assert!(p.ready(ms(0)));
        assert!(!p.ready(ms(5)));
        assert!(p.ready(ms(10)));
        assert!(p.ready(ms(45)));
        assert_eq!(p.missed(), 2);
        assert!(!p.ready(ms(49)));
        assert!(p.ready(ms(50)));
        assert_eq!(p.next_due(ms(50)), ms(60));
    }

    #[test]
    fn units() {
        assert_eq!(Duration::from_hz(100), Duration::from_ms(10));
        assert_eq!(Duration::from_hz(0), Duration::ZERO);
        assert_eq!(ms(5) - ms(7), Duration::ZERO); // never negative
        assert_eq!((ms(1) + Duration::from_us(250)).as_us(), 1250);
        assert!((Duration::from_us(2500).as_secs_f32() - 0.0025).abs() < 1e-9);
    }
}
