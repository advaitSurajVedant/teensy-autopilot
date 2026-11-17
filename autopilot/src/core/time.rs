//! Wrap-safe millisecond time. Everything takes `now_ms` as an argument so it
//! can be tested without a clock.

/// True once `now` has reached `deadline` (handles the u32 wrap after 49 days).
pub fn time_reached(now: u32, deadline: u32) -> bool {
    now.wrapping_sub(deadline) as i32 >= 0
}

/// Milliseconds from `since` to `now`.
pub fn elapsed(now: u32, since: u32) -> u32 {
    now.wrapping_sub(since)
}

/// Fires once per period. When calls are late it skips the missed periods
/// (counting them) instead of firing in a burst.
#[derive(Debug, Default, Clone)]
pub struct Periodic {
    period_ms: u32,
    next: u32,
    missed: u32,
    started: bool,
}

impl Periodic {
    pub const fn new(period_ms: u32) -> Self {
        Self {
            period_ms,
            next: 0,
            missed: 0,
            started: false,
        }
    }

    pub fn set_period(&mut self, period_ms: u32) {
        self.period_ms = period_ms;
    }

    pub fn period(&self) -> u32 {
        self.period_ms
    }

    pub fn missed(&self) -> u32 {
        self.missed
    }

    pub fn ready(&mut self, now: u32) -> bool {
        if self.period_ms == 0 {
            return false;
        }
        if !self.started {
            self.started = true;
            self.next = now.wrapping_add(self.period_ms);
            return true;
        }
        if !time_reached(now, self.next) {
            return false;
        }
        let late = now.wrapping_sub(self.next) / self.period_ms;
        self.missed += late;
        self.next = self.next.wrapping_add((late + 1) * self.period_ms);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn periodic_skips_missed_periods() {
        let mut p = Periodic::new(10);
        assert!(p.ready(0));
        assert!(!p.ready(5));
        assert!(p.ready(10));
        assert!(p.ready(45));
        assert_eq!(p.missed(), 2);
        assert!(!p.ready(49));
        assert!(p.ready(50));
    }

    #[test]
    fn wrap_safe() {
        assert!(time_reached(5, 0xFFFF_FFF0));
        assert!(!time_reached(0xFFFF_FFF0, 5));
        assert_eq!(elapsed(5, 0xFFFF_FFFB), 10);
    }
}
