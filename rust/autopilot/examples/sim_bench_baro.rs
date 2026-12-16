//! Host simulation of bench_baro: the real console, MS5611 driver and health
//! reporter talking to a simulated chip over stdin/stdout. Wrap it in a
//! pseudo-terminal to run tools/bench.py end to end without hardware:
//!
//!   python tools/sim_pty.py cargo run -q -p autopilot --example sim_bench_baro --features testkit
//!   python tools/bench.py run baro --no-upload --auto --port /dev/pts/N
use std::io::{BufRead, Write};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc;
use std::time::Duration;

use autopilot::core::{Instant, LogOutput, Periodic};
use autopilot::drivers::i2c::{Device, I2cManager};
use autopilot::drivers::ms5611::{self, Ms5611, Ms5611Config};
use autopilot::drivers::DeviceInfo;
use autopilot::messages::{BaroSample, Sample};
use autopilot::services::console::{self, Console, Context, FirmwareInfo, Outcome};
use autopilot::services::health_report::HealthReporter;

struct Stdout;
impl LogOutput for Stdout {
    fn write_str(&mut self, text: &str) {
        let mut o = std::io::stdout().lock();
        let _ = o.write_all(text.as_bytes());
        let _ = o.flush();
    }
}

/// Simulated MS5611: pressure noise shrinks with oversampling like the real part.
struct Chip {
    prom: [u16; 8],
    last: u8,
    conversion: u8,
    osr: u32,
    seed: u64,
}
impl Chip {
    fn noise(&mut self) -> f64 {
        // Sum of uniforms ~ normal(0, 1).
        let mut s = 0.0;
        for _ in 0..12 {
            self.seed = self
                .seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            s += (self.seed >> 11) as f64 / (1u64 << 53) as f64;
        }
        s - 6.0
    }
    fn handle(&mut self, w: &[u8], r: &mut [u8]) -> bool {
        if let Some(&c) = w.first() {
            self.last = c;
            if c & 0xE0 == 0x40 {
                self.conversion = if c & 0xF0 == 0x40 { 1 } else { 2 };
                self.osr = 256 << ((c & 0x0F) / 2);
            }
        }
        if r.len() == 2 {
            r.copy_from_slice(&self.prom[((self.last - 0xA0) / 2) as usize].to_be_bytes());
        } else if r.len() == 3 {
            let sigma = 40.0 * 4096.0 / self.osr as f64 / 8.0;
            let v = if self.conversion == 1 {
                (9_085_466.0 + sigma * self.noise()) as u32
            } else {
                8_569_150
            };
            r.copy_from_slice(&v.to_be_bytes()[1..]);
        }
        true
    }
}

fn main() {
    let mut prom = [0, 40127, 36924, 23317, 23282, 33464, 28312, 0];
    prom[7] |= ms5611::prom_crc4(prom) as u16;
    let mut chip = Chip {
        prom,
        last: 0,
        conversion: 0,
        osr: 4096,
        seed: 42,
    };
    let bus = autopilot::testkit::fakes::FakeI2c::new(move |_, w: &[u8], r: &mut [u8]| chip.handle(w, r));

    let (tx, rx) = mpsc::channel::<String>();
    std::thread::spawn(move || {
        for line in std::io::stdin().lock().lines().map_while(Result::ok) {
            if tx.send(line).is_err() {
                break;
            }
        }
    });

    let mut cfg = Ms5611Config::default();
    let mut baro = Ms5611::new();
    baro.configure(&cfg);
    let mut i2c: I2cManager<_, 1> = I2cManager::new(bus, clock);
    let mut console = Console::new(FirmwareInfo {
        name: "bench_baro",
        language: "rust-sim",
        version: "host",
    });
    let mut out = Stdout;
    let mut health = HealthReporter::default();
    let mut health_timer = Periodic::new(autopilot::core::Duration::from_secs(1));
    let schemas: &[(&str, &str)] = &[(BaroSample::STREAM, BaroSample::FIELDS)];
    i2c.begin(&mut [&mut baro as Device<'_, _>]);
    console.print_hello(&mut out);
    let start = std::time::Instant::now();
    loop {
        if NOW_US.load(Ordering::Relaxed) >= start.elapsed().as_micros() as u64 {
            std::thread::sleep(Duration::from_millis(1));
            continue;
        }
        let t = clock();
        while let Ok(text) = rx.try_recv() {
            for b in text.bytes().chain([b'\n']) {
                let Some(line) = console.feed(b) else {
                    continue;
                };
                let devices = [("baro", *baro.health())];
                let mut ctx = Context {
                    params: &mut cfg,
                    devices: &devices,
                    schemas,
                    help: &[],
                };
                let (restart, unknown) = match console.execute(&line, t, &mut ctx, &mut out) {
                    Outcome::Done => (false, false),
                    Outcome::Restart(_) => (true, false),
                    Outcome::Command(_) => (false, true),
                };
                baro.configure(&cfg);
                if restart {
                    i2c.restart(&mut [&mut baro as Device<'_, _>], "baro");
                    console::ok(&mut out, "restarted");
                }
                if unknown {
                    console::error(&mut out, "unknown command (try help)");
                }
            }
        }
        let next = i2c.run(&mut [&mut baro as Device<'_, _>]);
        if let Some(mut l) = baro.take_log_line() {
            if console.data_logging_enabled() {
                out.line(&mut l);
            }
        }
        if health_timer.ready(t) {
            health.report(&[("baro", *baro.health())], t, &mut out);
        }
        let wait = next.as_us().saturating_sub(t.as_us()).clamp(100, 2000);
        NOW_US.fetch_add(wait, Ordering::Relaxed);
    }
}

/// Simulated time in microseconds. It follows the PC's clock in small steps, so
/// when the PC is busy the data comes late but nothing is missing.
static NOW_US: AtomicU64 = AtomicU64::new(0);

fn clock() -> Instant {
    Instant::from_us(NOW_US.load(Ordering::Relaxed))
}
