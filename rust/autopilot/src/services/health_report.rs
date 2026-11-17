//! Once-a-second `health,<t>,<device>,<state>,<ok>,<errors>,<rate_hz>` lines.

use crate::core::{Health, LogLine, LogOutput};

pub const HEALTH_FIELDS: &str = "device,state,ok,errors,rate_hz";
pub const MAX_DEVICES: usize = 12;

#[derive(Default)]
pub struct HealthReporter {
    last_ms: Option<u32>,
    last_ok: [u32; MAX_DEVICES],
}

impl HealthReporter {
    pub fn report(
        &mut self,
        devices: &[(&'static str, Health)],
        now: u32,
        out: &mut dyn LogOutput,
    ) {
        let dt = self
            .last_ms
            .map_or(0.0, |t| now.wrapping_sub(t) as f32 / 1000.0);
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
        self.last_ms = Some(now);
    }
}

/// `#schema,<stream>,t_ms,<fields>`
pub fn write_schema(out: &mut dyn LogOutput, stream: &str, fields: &str) {
    let mut l = LogLine::new();
    l.raw("#schema,").raw(stream).raw(",t_ms,").raw(fields);
    out.line(&mut l);
}
