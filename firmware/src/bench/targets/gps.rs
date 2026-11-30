//! bench_gps: the PA1010D on Serial2, plus raw-byte diagnostics.

use crate::bench::{log_line, BenchTarget, Hw};
use autopilot::core::params::Params;
use autopilot::core::Periodic;
use autopilot::core::{Duration, Health, Instant, LogLine, LogOutput};
use autopilot::drivers::gps::{Gps, GpsConfig};
use autopilot::drivers::DeviceInfo;
use autopilot::messages::{GpsSample, Sample};

#[derive(Default)]
pub struct Target {
    dev: Gps,
    cfg: GpsConfig,
    stats: Periodic,
}
impl Target {
    pub fn params_ref(&self) -> &dyn Params {
        &self.cfg
    }
}
impl BenchTarget for Target {
    const NAME: &'static str = "bench_gps";
    const DEVICE: &'static str = "gps";
    fn schemas(&self) -> &'static [(&'static str, &'static str)] {
        &[
            (GpsSample::STREAM, GpsSample::FIELDS),
            ("gpsstat", "bytes,sentences,checksum_errors,baud"),
        ]
    }
    fn params(&mut self) -> &mut dyn Params {
        &mut self.cfg
    }
    fn health(&self) -> Health {
        *self.dev.health()
    }
    fn begin(&mut self, hw: &mut Hw, now: Instant, _: &mut dyn LogOutput) {
        self.dev.configure(&self.cfg);
        self.dev.begin(&mut hw.gps, now);
        self.stats = Periodic::new(Duration::from_secs(1));
    }
    fn poll(&mut self, hw: &mut Hw, now: Instant, log: &mut dyn LogOutput, logging: bool) {
        self.dev.poll(&mut hw.gps, now);
        self.dev.update_health(now);
        log_line(log, self.dev.take_log_line(), logging);
        if self.stats.ready(now) {
            let p = self.dev.parser();
            let mut l = LogLine::start("gpsstat", now);
            l.u(p.bytes())
                .u(p.sentences())
                .u(p.checksum_errors())
                .u(self.dev.current_baud());
            log_line(log, Some(l), logging);
            // What the wire carries: readable NMEA = wiring OK, garbage = wrong
            // baud, nothing = no signal on pin 7 (check GPS TX -> RX2, power).
            let mut raw = LogLine::start("#gpsraw", now);
            raw.s(&p.recent());
            log_line(log, Some(raw), logging);
        }
    }
}
