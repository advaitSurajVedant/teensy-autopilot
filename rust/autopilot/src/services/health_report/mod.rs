//! Once-a-second `health,<t_us>,<device>,<state>,<ok>,<errors>,<rate_hz>` lines.

use crate::core::{Health, Instant, LogLine, LogOutput};

pub const HEALTH_FIELDS: &str = "device,state,ok,errors,rate_hz";
pub const MAX_DEVICES: usize = 12;

#[derive(Default)]
pub struct HealthReporter {
    last: Option<Instant>,
    last_ok: [u32; MAX_DEVICES],
}

impl HealthReporter {
    pub fn report(
        &mut self,
        devices: &[(&'static str, Health)],
        now: Instant,
        out: &mut dyn LogOutput,
    ) {
        let dt = self.last.map_or(0.0, |t| (now - t).as_secs_f32());
        for (i, (name, h)) in devices.iter().enumerate().take(MAX_DEVICES) {
            let rate = if dt > 0.0 {
                h.ok_count().wrapping_sub(self.last_ok[i]) as f32 / dt
            } else {
                0.0
            };
            self.last_ok[i] = h.ok_count();
            let mut l = LogLine::start("health", now);
            l.s(name)
                .s(h.state().as_str())
                .u(h.ok_count())
                .u(h.error_count())
                .f(rate, 1);
            out.line(&mut l);
        }
        self.last = Some(now);
    }
}

/// `#schema,<stream>,t_us,<fields>`
pub fn write_schema(out: &mut dyn LogOutput, stream: &str, fields: &str) {
    let mut l = LogLine::new();
    l.raw("#schema,").raw(stream).raw(",t_us,").raw(fields);
    out.line(&mut l);
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
