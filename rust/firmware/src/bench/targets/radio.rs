//! bench_radio: the ELRS receiver in MAVLink mode on Serial2, with telemetry.

use crate::bench::{log_line, BenchTarget, Hw};
use autopilot::core::params::Params;
use autopilot::core::Periodic;
use autopilot::core::{Duration, Health, Instant, LogOutput};
use autopilot::drivers::radio::{Radio, RadioConfig};
use autopilot::drivers::DeviceInfo;
use autopilot::messages::{ControlStatus, RadioStats, RcSample, Sample, VehicleState};
use autopilot::services::telemetry::{Telemetry, TelemetryConfig};

#[derive(Default)]
pub struct Config {
    radio: RadioConfig,
    telemetry: TelemetryConfig,
}
autopilot::impl_param_group!(Config { radio, telemetry });

#[derive(Default)]
pub struct Target {
    dev: Radio,
    cfg: Config,
    telemetry: Telemetry,
    stats: Periodic,
}
impl Target {
    pub fn params_ref(&self) -> &dyn Params {
        &self.cfg
    }
}
impl BenchTarget for Target {
    const NAME: &'static str = "bench_radio";
    const DEVICE: &'static str = "radio";
    fn schemas(&self) -> &'static [(&'static str, &'static str)] {
        &[
            (RcSample::STREAM, RcSample::FIELDS),
            (RadioStats::STREAM, RadioStats::FIELDS),
        ]
    }
    fn params(&mut self) -> &mut dyn Params {
        &mut self.cfg
    }
    fn health(&self) -> Health {
        *self.dev.health()
    }
    fn begin(&mut self, hw: &mut Hw, now: Instant, _: &mut dyn LogOutput) {
        self.dev = Radio::new();
        self.dev.configure(&self.cfg.radio);
        self.dev.begin(&mut hw.radio, now);
        self.stats = Periodic::new(Duration::from_secs(1));
    }
    fn poll(&mut self, hw: &mut Hw, now: Instant, log: &mut dyn LogOutput, logging: bool) {
        let mut budget = 0;
        while let Some(frame) = self.dev.poll(&mut hw.radio, now, &mut budget) {
            // A ground station on the ELRS TX can list/change these params.
            self.telemetry
                .on_frame(&frame, &mut self.dev, &mut hw.radio, &mut self.cfg);
        }
        self.dev.update_health(now);
        log_line(log, self.dev.take_log_line(), logging);
        let state = VehicleState {
            t: now,
            ..Default::default()
        };
        let tel_cfg = self.cfg.telemetry;
        self.telemetry.tick(
            now,
            &tel_cfg,
            &mut self.dev,
            &mut hw.radio,
            &self.cfg,
            &state,
            &ControlStatus::default(),
            0,
        );
        if self.stats.ready(now) {
            log_line(log, Some(self.dev.stats(now).log()), logging);
        }
    }
}
