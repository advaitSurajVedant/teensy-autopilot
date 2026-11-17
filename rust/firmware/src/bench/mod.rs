//! The device under test for the `bench` binary, chosen by a `bench-*` feature.
//! Every target implements [`BenchTarget`]; the RTIC app in bin/bench.rs does the
//! rest (console, health reports, USB). Mirrors src/bench/bench_main.cpp in C++.

use autopilot::core::params::{ParamInfo, ParamKind, Params, REBOOT};
use autopilot::core::{Health, LogLine, LogOutput};
use firmware::platform::{i2c::SensorBus, sd::SdPins, uart::UartPort};
use teensy4_bsp::hal::gpio::Output;

/// Hardware the bench loop owns (UARTs/PWM/USB are reached through their global slots).
pub struct Hw {
    pub i2c: SensorBus,
    pub xshut: Output,
    pub gps: UartPort,
    pub radio: UartPort,
    pub sd: Option<SdPins>,
}

pub trait BenchTarget: Default {
    /// Firmware name, e.g. "bench_baro".
    const NAME: &'static str;
    /// Device name in health lines and `restart <device>`.
    const DEVICE: &'static str;
    fn schemas(&self) -> &'static [(&'static str, &'static str)];
    fn params(&mut self) -> &mut dyn Params;
    fn health(&self) -> Health;
    fn begin(&mut self, hw: &mut Hw, now: u32, log: &mut dyn LogOutput);
    fn poll(&mut self, hw: &mut Hw, now: u32, log: &mut dyn LogOutput, logging: bool);
    /// Firmware-specific console commands; return false if unknown.
    fn command(
        &mut self,
        _hw: &mut Hw,
        _args: &[&str],
        _now: u32,
        _out: &mut dyn LogOutput,
    ) -> bool {
        false
    }
    fn help(&self) -> &'static [&'static str] {
        &[]
    }
}

/// The target's parameters plus the bench-wide ones (i2c.hz).
pub struct BenchParams<'a> {
    pub target: &'a mut Target,
    pub i2c_khz: &'a mut i32,
}

static I2C_INFO: ParamInfo = ParamInfo {
    name: "i2c.hz",
    kind: ParamKind::Int,
    min: 100_000.0,
    max: 400_000.0,
    flags: REBOOT,
    help: "I2C clock",
};

impl Params for BenchParams<'_> {
    fn count(&self) -> usize {
        1 + unsafe_count(self.target)
    }
    fn info(&self, i: usize) -> &'static ParamInfo {
        if i == 0 {
            &I2C_INFO
        } else {
            info_of(self.target, i - 1)
        }
    }
    fn get(&self, i: usize) -> f32 {
        if i == 0 {
            (*self.i2c_khz * 1000) as f32
        } else {
            get_of(self.target, i - 1)
        }
    }
    fn store(&mut self, i: usize, v: f32) {
        if i == 0 {
            *self.i2c_khz = (v / 1000.0) as i32;
        } else {
            self.target.params().store(i - 1, v);
        }
    }
}

// Read-only access helpers (params() needs &mut; these copy the target's config view).
fn unsafe_count(t: &Target) -> usize {
    t.params_ref().count()
}
fn info_of(t: &Target, i: usize) -> &'static ParamInfo {
    t.params_ref().info(i)
}
fn get_of(t: &Target, i: usize) -> f32 {
    t.params_ref().get(i)
}

#[allow(dead_code)]
fn log_line(log: &mut dyn LogOutput, line: Option<LogLine>, logging: bool) {
    if let (Some(mut l), true) = (line, logging) {
        log.line(&mut l);
    }
}

// ---------------------------------------------------------------- I2C sensors
#[cfg(feature = "bench-imu")]
mod target {
    use super::*;
    use autopilot::drivers::bno085::{Bno085, Bno085Config};
    use autopilot::drivers::DeviceInfo;
    use autopilot::messages::{ImuSample, Sample};

    #[derive(Default)]
    pub struct Target {
        dev: Bno085,
        cfg: Bno085Config,
    }
    impl Target {
        pub fn params_ref(&self) -> &dyn Params {
            &self.cfg
        }
    }
    impl BenchTarget for Target {
        const NAME: &'static str = "bench_imu";
        const DEVICE: &'static str = "imu";
        fn schemas(&self) -> &'static [(&'static str, &'static str)] {
            &[(ImuSample::STREAM, ImuSample::FIELDS)]
        }
        fn params(&mut self) -> &mut dyn Params {
            &mut self.cfg
        }
        fn health(&self) -> Health {
            *self.dev.health()
        }
        fn begin(&mut self, _: &mut Hw, now: u32, _: &mut dyn LogOutput) {
            self.dev.begin(&self.cfg, now);
        }
        fn poll(&mut self, hw: &mut Hw, now: u32, log: &mut dyn LogOutput, logging: bool) {
            self.dev.poll(&mut hw.i2c, &self.cfg, now);
            self.dev.update_health(now);
            log_line(log, self.dev.take_log_line(), logging);
        }
    }
}

#[cfg(feature = "bench-baro")]
mod target {
    use super::*;
    use autopilot::drivers::ms5611::{Ms5611, Ms5611Config};
    use autopilot::drivers::DeviceInfo;
    use autopilot::messages::{BaroSample, Sample};

    #[derive(Default)]
    pub struct Target {
        dev: Ms5611,
        cfg: Ms5611Config,
    }
    impl Target {
        pub fn params_ref(&self) -> &dyn Params {
            &self.cfg
        }
    }
    impl BenchTarget for Target {
        const NAME: &'static str = "bench_baro";
        const DEVICE: &'static str = "baro";
        fn schemas(&self) -> &'static [(&'static str, &'static str)] {
            &[(BaroSample::STREAM, BaroSample::FIELDS)]
        }
        fn params(&mut self) -> &mut dyn Params {
            &mut self.cfg
        }
        fn health(&self) -> Health {
            *self.dev.health()
        }
        fn begin(&mut self, _: &mut Hw, now: u32, _: &mut dyn LogOutput) {
            self.dev.begin(&self.cfg, now);
        }
        fn poll(&mut self, hw: &mut Hw, now: u32, log: &mut dyn LogOutput, logging: bool) {
            self.dev.poll(&mut hw.i2c, &self.cfg, now);
            self.dev.update_health(now);
            log_line(log, self.dev.take_log_line(), logging);
        }
    }
}

#[cfg(feature = "bench-airspeed")]
mod target {
    use super::*;
    use autopilot::drivers::ms4525do::{Ms4525Config, Ms4525do};
    use autopilot::drivers::DeviceInfo;
    use autopilot::messages::{AirspeedSample, Sample};

    #[derive(Default)]
    pub struct Target {
        dev: Ms4525do,
        cfg: Ms4525Config,
    }
    impl Target {
        pub fn params_ref(&self) -> &dyn Params {
            &self.cfg
        }
    }
    impl BenchTarget for Target {
        const NAME: &'static str = "bench_airspeed";
        const DEVICE: &'static str = "airspeed";
        fn schemas(&self) -> &'static [(&'static str, &'static str)] {
            &[(AirspeedSample::STREAM, AirspeedSample::FIELDS)]
        }
        fn params(&mut self) -> &mut dyn Params {
            &mut self.cfg
        }
        fn health(&self) -> Health {
            *self.dev.health()
        }
        fn begin(&mut self, _: &mut Hw, now: u32, _: &mut dyn LogOutput) {
            self.dev.begin(&self.cfg, now);
        }
        fn poll(&mut self, hw: &mut Hw, now: u32, log: &mut dyn LogOutput, logging: bool) {
            self.dev.poll(&mut hw.i2c, &self.cfg, now);
            self.dev.update_health(now);
            log_line(log, self.dev.take_log_line(), logging);
        }
    }
}

#[cfg(feature = "bench-range")]
mod target {
    use super::*;
    use autopilot::drivers::vl53l1x::{Vl53l1x, Vl53l1xConfig};
    use autopilot::drivers::DeviceInfo;
    use autopilot::messages::{RangeSample, Sample};

    #[derive(Default)]
    pub struct Target {
        dev: Vl53l1x,
        cfg: Vl53l1xConfig,
    }
    impl Target {
        pub fn params_ref(&self) -> &dyn Params {
            &self.cfg
        }
    }
    impl BenchTarget for Target {
        const NAME: &'static str = "bench_range";
        const DEVICE: &'static str = "range";
        fn schemas(&self) -> &'static [(&'static str, &'static str)] {
            &[(RangeSample::STREAM, RangeSample::FIELDS)]
        }
        fn params(&mut self) -> &mut dyn Params {
            &mut self.cfg
        }
        fn health(&self) -> Health {
            *self.dev.health()
        }
        fn begin(&mut self, hw: &mut Hw, now: u32, _: &mut dyn LogOutput) {
            self.dev.begin(&mut hw.xshut, now);
        }
        fn poll(&mut self, hw: &mut Hw, now: u32, log: &mut dyn LogOutput, logging: bool) {
            self.dev.poll(&mut hw.i2c, &mut hw.xshut, &self.cfg, now);
            self.dev.update_health(now);
            log_line(log, self.dev.take_log_line(), logging);
        }
    }
}

// ---------------------------------------------------------------- GPS
#[cfg(feature = "bench-gps")]
mod target {
    use super::*;
    use autopilot::core::Periodic;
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
        fn begin(&mut self, hw: &mut Hw, now: u32, _: &mut dyn LogOutput) {
            self.dev.begin(&mut hw.gps, &self.cfg, now);
            self.stats = Periodic::new(1000);
        }
        fn poll(&mut self, hw: &mut Hw, now: u32, log: &mut dyn LogOutput, logging: bool) {
            self.dev.poll(&mut hw.gps, &self.cfg, now);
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
                // baud, nothing = no signal on pin 0 (check GPS TX -> RX1, power).
                let mut raw = LogLine::start("#gpsraw", now);
                raw.s(&p.recent());
                log_line(log, Some(raw), logging);
            }
        }
    }
}

// ---------------------------------------------------------------- ELRS radio
#[cfg(feature = "bench-radio")]
mod target {
    use super::*;
    use autopilot::core::Periodic;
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
        fn begin(&mut self, hw: &mut Hw, now: u32, _: &mut dyn LogOutput) {
            self.dev = Radio::new();
            self.dev.begin(&mut hw.radio, &self.cfg.radio, now);
            self.stats = Periodic::new(1000);
        }
        fn poll(&mut self, hw: &mut Hw, now: u32, log: &mut dyn LogOutput, logging: bool) {
            let mut budget = 0;
            while let Some(frame) = self
                .dev
                .poll(&mut hw.radio, &self.cfg.radio, now, &mut budget)
            {
                // A ground station on the ELRS TX can list/change these params.
                self.telemetry
                    .on_frame(&frame, &mut self.dev, &mut hw.radio, &mut self.cfg);
            }
            self.dev.update_health(now);
            log_line(log, self.dev.take_log_line(), logging);
            let state = VehicleState {
                t_ms: now,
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
}

// ---------------------------------------------------------------- microSD
#[cfg(feature = "bench-sd")]
mod target {
    use super::*;
    use autopilot::core::{params::LIVE, Periodic};
    use firmware::platform::sd::{SdLogger, SdStats};

    pub struct Config {
        test_kb: i32,
        lines_per_s: i32,
        flush_ms: i32,
    }
    impl Default for Config {
        fn default() -> Self {
            Self {
                test_kb: 1024,
                lines_per_s: 200,
                flush_ms: 1000,
            }
        }
    }
    autopilot::impl_params!(Config {
        test_kb: Int "sd.test_kb" [16, 65536] LIVE "self-test size, KiB",
        lines_per_s: Int "sd.lines_s" [0, 5000] LIVE "synthetic log lines per second",
        flush_ms: Int "sd.flush_ms" [10, 10000] LIVE "flush interval",
    });
    const _: u8 = LIVE;

    #[derive(Default)]
    pub struct Target {
        sd: Option<SdLogger>,
        cfg: Config,
        health: Health,
        stats: Periodic,
        lines: Periodic,
        counter: u32,
    }
    impl Target {
        pub fn params_ref(&self) -> &dyn Params {
            &self.cfg
        }
        fn self_test(&mut self, now: u32, log: &mut dyn LogOutput) {
            let Some(sd) = self.sd.as_mut() else { return };
            let (ok, w, r) = sd.self_test(self.cfg.test_kb as u32 * 1024);
            let mut l = LogLine::start("sdtest", now);
            l.b(ok).u(self.cfg.test_kb as u32).f(w, 1).f(r, 1);
            log.line(&mut l);
            if ok {
                self.health.sample_ok(now);
            } else {
                self.health.error(1);
            }
        }
    }
    impl BenchTarget for Target {
        const NAME: &'static str = "bench_sd";
        const DEVICE: &'static str = "sd";
        fn schemas(&self) -> &'static [(&'static str, &'static str)] {
            &[
                ("sdtest", "ok,kib,write_kBps,read_kBps"),
                (SdStats::STREAM, SdStats::FIELDS),
            ]
        }
        fn params(&mut self) -> &mut dyn Params {
            &mut self.cfg
        }
        fn health(&self) -> Health {
            self.health
        }
        fn help(&self) -> &'static [&'static str] {
            &["sdtest  (write/read/verify a test file)"]
        }
        fn begin(&mut self, hw: &mut Hw, now: u32, log: &mut dyn LogOutput) {
            if self.sd.is_none() {
                if let Some(pins) = hw.sd.take() {
                    self.sd = Some(SdLogger::new(pins));
                }
            }
            self.health.starting(now);
            self.self_test(now, log);
            if let Some(sd) = self.sd.as_mut() {
                if sd.begin() {
                    let mut l = LogLine::start("#sd_file", now);
                    l.s(sd.file_name());
                    log.line(&mut l);
                }
            }
            self.stats = Periodic::new(1000);
        }
        fn poll(&mut self, _: &mut Hw, now: u32, log: &mut dyn LogOutput, logging: bool) {
            let Some(sd) = self.sd.as_mut() else { return };
            self.lines.set_period(if self.cfg.lines_per_s > 0 {
                (1000 / self.cfg.lines_per_s).max(1) as u32
            } else {
                0
            });
            // The bench loop runs every ms, so above 1000 lines/s write several per tick.
            let per_tick = (self.cfg.lines_per_s / 1000).max(1);
            if self.lines.ready(now) {
                for _ in 0..per_tick {
                    self.counter += 1;
                    let mut l = LogLine::start("synthetic", now);
                    l.u(self.counter)
                        .f(101_325.0, 1)
                        .f(0.12345, 5)
                        .f(-0.98765, 5)
                        .f(23.45, 2);
                    if !sd.write(l.finish().as_bytes()) {
                        self.health.error(1);
                    }
                }
            }
            sd.flush_if_due(now, self.cfg.flush_ms as u32);
            if self.stats.ready(now) {
                let s = sd.take_stats(now);
                if s.ok {
                    self.health.sample_ok(now);
                }
                log_line(log, Some(s.log()), logging);
            }
        }
        fn command(
            &mut self,
            _: &mut Hw,
            args: &[&str],
            now: u32,
            out: &mut dyn LogOutput,
        ) -> bool {
            if args.first() == Some(&"sdtest") {
                self.self_test(now, out);
                return true;
            }
            false
        }
    }
}

// ---------------------------------------------------------------- servo outputs
#[cfg(feature = "bench-pwm")]
mod target {
    use super::*;
    use autopilot::core::params::RESTART;
    use autopilot::core::Periodic;
    use autopilot::drivers::servo::CHANNELS;
    use autopilot::services::console;
    use firmware::platform::servo_pwm;

    pub struct Config {
        rate_hz: i32,
    }
    impl Default for Config {
        fn default() -> Self {
            Self { rate_hz: 50 }
        }
    }
    autopilot::impl_params!(Config { rate_hz: Int "pwm.rate_hz" [40, 400] RESTART "frame rate" });
    const _: u8 = RESTART;

    #[derive(Default)]
    pub struct Target {
        cfg: Config,
        health: Health,
        armed: bool,
        sweep: Option<(usize, u32)>, // (channel or 12 = all, start time)
        log_timer: Periodic,
    }
    impl Target {
        pub fn params_ref(&self) -> &dyn Params {
            &self.cfg
        }
    }
    fn parse_channel(s: &str) -> Option<usize> {
        if s == "all" {
            return Some(CHANNELS);
        }
        s.parse::<usize>()
            .ok()
            .filter(|c| (1..=CHANNELS).contains(c))
            .map(|c| c - 1)
    }
    impl BenchTarget for Target {
        const NAME: &'static str = "bench_pwm";
        const DEVICE: &'static str = "pwm";
        fn schemas(&self) -> &'static [(&'static str, &'static str)] {
            &[(
                "pwm",
                "armed,ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8,ch9,ch10,ch11,ch12,loop_us,loop_count",
            )]
        }
        fn params(&mut self) -> &mut dyn Params {
            &mut self.cfg
        }
        fn health(&self) -> Health {
            self.health
        }
        fn help(&self) -> &'static [&'static str] {
            &[
                "arm | disarm  (enables outputs; PROPS OFF)",
                "pwm <ch|all> <us|off>",
                "sweep <ch|all>",
            ]
        }
        fn begin(&mut self, _: &mut Hw, now: u32, _: &mut dyn LogOutput) {
            let rate = self.cfg.rate_hz as u32;
            servo_pwm::with(|f| {
                f.all_off();
                f.set_rate(rate);
            });
            self.armed = false;
            self.sweep = None;
            self.health.starting(now);
            self.health.sample_ok(now);
            self.log_timer = Periodic::new(100);
        }
        fn poll(&mut self, _: &mut Hw, now: u32, log: &mut dyn LogOutput, logging: bool) {
            if let Some((ch, start)) = self.sweep {
                let t = now.wrapping_sub(start) % 4000;
                let us = if t < 2000 {
                    1000 + t / 2
                } else {
                    2000 - (t - 2000) / 2
                } as u16;
                servo_pwm::with(|f| {
                    for i in 0..CHANNELS {
                        if ch == CHANNELS || i == ch {
                            f.set(i, us);
                        }
                    }
                });
            }
            self.health.sample_ok(now);
            if self.log_timer.ready(now) && logging {
                let pulses = servo_pwm::with(|f| f.pulses()).unwrap_or([0; CHANNELS]);
                let mut l = LogLine::start("pwm", now);
                l.b(self.armed);
                for p in pulses {
                    l.u(p as u32);
                }
                l.u(0).u(0); // no loopback measurement in the Rust bench yet
                log.line(&mut l);
            }
        }
        fn command(
            &mut self,
            _: &mut Hw,
            args: &[&str],
            now: u32,
            out: &mut dyn LogOutput,
        ) -> bool {
            match args {
                ["arm"] => {
                    self.armed = true;
                    console::ok(out, "ARMED: outputs live. Remove propellers!");
                }
                ["disarm"] => {
                    self.armed = false;
                    self.sweep = None;
                    servo_pwm::with(|f| f.all_off());
                    console::ok(out, "disarmed, all outputs off");
                }
                ["pwm", ch, value] => {
                    if !self.armed {
                        console::error(out, "arm first");
                    } else if let Some(ch) = parse_channel(ch) {
                        self.sweep = None;
                        let off = *value == "off";
                        let us = value.parse::<u16>().unwrap_or(0);
                        let ok = servo_pwm::with(|f| {
                            let mut ok = true;
                            for i in 0..CHANNELS {
                                if ch == CHANNELS || i == ch {
                                    if off {
                                        f.off(i);
                                    } else {
                                        ok &= f.set(i, us);
                                    }
                                }
                            }
                            ok
                        });
                        if ok == Some(true) {
                            console::ok(out, "pwm");
                        } else {
                            console::error(out, "500..2500 us");
                        }
                    } else {
                        console::error(out, "usage: pwm <ch 1-12|all> <us|off>");
                    }
                }
                ["sweep", ch] => {
                    if !self.armed {
                        console::error(out, "arm first");
                    } else if let Some(ch) = parse_channel(ch) {
                        self.sweep = Some((ch, now));
                        console::ok(out, "sweeping 1000->2000->1000 us over 4 s");
                    }
                }
                _ => return false,
            }
            let mut l = LogLine::start("#armed", now);
            l.b(self.armed);
            out.line(&mut l);
            true
        }
    }
}

pub use target::Target;
