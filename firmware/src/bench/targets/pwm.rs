//! bench_pwm: the 12 servo/ESC outputs (arm, set, sweep).

use crate::bench::{BenchTarget, Hw};
use autopilot::core::params::Params;
use autopilot::core::params::RESTART;
use autopilot::core::Periodic;
use autopilot::core::{Duration, Health, Instant, LogLine, LogOutput};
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
    sweep: Option<(usize, Instant)>, // (channel or 12 = all, start time)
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
    fn begin(&mut self, _: &mut Hw, now: Instant, _: &mut dyn LogOutput) {
        let rate = self.cfg.rate_hz as u32;
        servo_pwm::with(|f| {
            f.all_off();
            f.set_rate(rate);
        });
        self.armed = false;
        self.sweep = None;
        self.health.starting(now);
        self.health.sample_ok(now);
        self.log_timer = Periodic::new(Duration::from_ms(100));
    }
    fn poll(&mut self, _: &mut Hw, now: Instant, log: &mut dyn LogOutput, logging: bool) {
        if let Some((ch, start)) = self.sweep {
            let t = ((now - start).as_ms() % 4000) as u32;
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
        now: Instant,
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
