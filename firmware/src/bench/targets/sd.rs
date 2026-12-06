//! bench_sd: the built-in microSD slot (self test + synthetic logging load).

use crate::bench::{log_line, BenchTarget, Hw};
use autopilot::core::params::Params;
use autopilot::core::{params::LIVE, Periodic};
use autopilot::core::{Duration, Health, Instant, LogLine, LogOutput};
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
    active: bool,
}
impl Target {
    pub fn params_ref(&self) -> &dyn Params {
        &self.cfg
    }
    fn self_test(&mut self, now: Instant, log: &mut dyn LogOutput) {
        let Some(sd) = self.sd.as_mut() else { return };
        let (ok, w, r) = sd.self_test(self.cfg.test_kb as u32 * 1024);
        log.write_str("#sd_diag,");
        log.write_str(&sd.diagnostic);
        log.write_str("\n");
        // Raw multi-block read off the card, no filesystem: the bus ceiling.
        #[cfg(not(feature = "sd-spi"))]
        let raw = sd.raw_read_kbps(self.cfg.test_kb as u32).unwrap_or(0.0);
        #[cfg(feature = "sd-spi")]
        let raw = 0.0;
        let mut l = LogLine::start("sdtest", now);
        l.b(ok).u(self.cfg.test_kb as u32).f(w, 1).f(r, 1).f(raw, 1).s(sd.bus());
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
            ("sdtest", "ok,kib,write_kBps,read_kBps,raw_read_kBps,bus"),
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
        &["sdtest  (write/read/verify a test file, then a raw read speed test)", "sd start | stop | verify | status"]
    }
    fn begin(&mut self, hw: &mut Hw, now: Instant, log: &mut dyn LogOutput) {
        if self.sd.is_none() {
            if let Some(pins) = hw.sd.take() {
                self.sd = Some(SdLogger::new(pins));
            }
        }
        self.active = true;
        self.health.starting(now);
        self.self_test(now, log);
        if let Some(sd) = self.sd.as_mut() {
            if sd.begin() {
                let mut l = LogLine::start("#sd_file", now);
                l.s(sd.file_name());
                log.line(&mut l);
            }
        }
        self.stats = Periodic::new(Duration::from_secs(1));
    }
    fn poll(&mut self, _: &mut Hw, now: Instant, log: &mut dyn LogOutput, logging: bool) {
        let Some(sd) = self.sd.as_mut() else { return };
        self.lines
            .set_period(Duration::from_hz(self.cfg.lines_per_s.min(1000)));
        // The bench loop runs every ms, so above 1000 lines/s write several per tick.
        let per_tick = (self.cfg.lines_per_s / 1000).max(1);
        if self.active && self.cfg.lines_per_s > 0 && self.lines.ready(now) {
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
        sd.flush_if_due(now, Duration::from_ms_param(self.cfg.flush_ms));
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
        now: Instant,
        out: &mut dyn LogOutput,
    ) -> bool {
        if args.first() == Some(&"sdtest") {
            self.self_test(now, out);
            return true;
        }
        if args.first() == Some(&"sd") {
            let Some(sd) = self.sd.as_mut() else { return true; };
            let mut line = LogLine::start("#sd_result", now);
            match args.get(1).copied() {
                Some("stop") => { self.active = false; line.s("stop").b(sd.stop()).s(sd.file_name()); }
                Some("start") => {
                    let ok = if self.active && sd.ok() { true } else { sd.begin() };
                    self.active = true; line.s("start").b(ok).s(sd.file_name());
                }
                Some("verify") => {
                    let (ok, bytes) = if self.active { (false, 0) } else { sd.verify() };
                    line.s("verify").b(ok).u(bytes).s(sd.file_name());
                }
                Some("status") => { line.s("status").b(sd.ok()).s(sd.file_name()).b(self.active); }
                _ => { out.write_str("#error,usage: sd start|stop|verify|status\n"); return true; }
            }
            out.line(&mut line);
            return true;
        }
        false
    }
}
