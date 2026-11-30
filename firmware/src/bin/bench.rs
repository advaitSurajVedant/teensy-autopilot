//! Bring-up firmware for ONE peripheral at a time. Build with exactly one
//! `bench-*` feature (PlatformIO's bench_* environments do this):
//!
//!     cargo build --release --bin bench --features bench-baro
//!
//! Same behaviour and output as the C++ bench firmware: `#hello`/`#schema`
//! lines, one CSV line per sample, a `health` line every second, and the
//! console (`help`, `params`, `set`, `restart`, ...). Plug in only that device.
#![no_std]
#![no_main]

#[cfg(not(any(
    feature = "bench-imu",
    feature = "bench-baro",
    feature = "bench-airspeed",
    feature = "bench-range",
    feature = "bench-gps",
    feature = "bench-radio",
    feature = "bench-sd",
    feature = "bench-pwm"
)))]
compile_error!("enable exactly one bench-* feature, e.g. --features bench-baro");

#[path = "../bench/mod.rs"]
mod bench;

#[rtic::app(device = teensy4_bsp, peripherals = true, dispatchers = [KPP])]
mod app {
    use autopilot::core::{Duration, LogLine, LogOutput, Periodic};
    use autopilot::services::console::{self, Console, Context, FirmwareInfo, Outcome};
    use autopilot::services::health_report::HealthReporter;
    use firmware::platform::{clock, servo_pwm, uart, usb};
    use firmware::{board, build_info};
    use rtic_monotonics::systick::prelude::*;

    use crate::bench::{BenchTarget, Hw, Target};

    systick_monotonic!(Mono, 1000);

    #[shared]
    struct Shared {}

    #[local]
    struct Local {
        hw: Hw,
        target: Target,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        let b = board::init(cx.device, 400, 9600, 460_800);
        Mono::start(cx.core.SYST, teensy4_bsp::board::ARM_FREQUENCY);
        usb::install(usb::UsbSerial::new(b.usb));
        let gps = uart::install(uart::Port::Gps, b.gps_uart);
        let radio = uart::install(uart::Port::Radio, b.radio_uart);
        servo_pwm::install(servo_pwm::ServoPwm::new(b.servo_pins, b.pit, 50));
        b.led.set();
        let hw = Hw {
            i2c: Some(b.i2c),
            xshut: Some(b.xshut),
            gps,
            radio,
            sd: b.sd_pins,
        };
        bench_loop::spawn().ok();
        (
            Shared {},
            Local {
                hw,
                target: Target::default(),
            },
        )
    }

    #[task(binds = USB_OTG1, priority = 2)]
    fn usb_irq(_: usb_irq::Context) {
        usb::on_interrupt();
    }

    #[task(binds = LPUART4, priority = 3)]
    fn gps_irq(_: gps_irq::Context) {
        uart::on_interrupt(uart::Port::Gps);
    }

    #[task(binds = LPUART6, priority = 3)]
    fn radio_irq(_: radio_irq::Context) {
        uart::on_interrupt(uart::Port::Radio);
    }

    #[task(binds = PIT, priority = 4)]
    fn pwm_irq(_: pwm_irq::Context) {
        servo_pwm::on_interrupt();
    }

    #[task(local = [hw, target], priority = 1)]
    async fn bench_loop(cx: bench_loop::Context) {
        let bench_loop::LocalResources { hw, target, .. } = cx.local;
        let info = FirmwareInfo {
            name: Target::NAME,
            language: "rust",
            version: build_info::VERSION,
        };
        let mut console = Console::new(info);
        let mut log = usb::UsbLog;
        let mut health = HealthReporter::default();
        let mut health_timer = Periodic::new(Duration::from_secs(1));
        let mut i2c_khz: i32 = 400;

        // Give the PC a moment to open the port, then introduce ourselves.
        Mono::delay(1500.millis()).await;
        target.begin(hw, clock::now(), &mut log);
        console.print_hello(&mut log);

        loop {
            let now = clock::now();
            usb::on_interrupt(); // keep USB moving even between interrupts

            while let Some(b) = usb::read() {
                let Some(line) = console.feed(b) else {
                    continue;
                };
                let devices = [(Target::DEVICE, target.health())];
                let schemas = target.schemas();
                let help = target.help();
                let outcome = {
                    let mut params = crate::bench::BenchParams {
                        target: &mut *target,
                        i2c_khz: &mut i2c_khz,
                    };
                    let mut ctx = Context {
                        params: &mut params,
                        devices: &devices,
                        schemas,
                        help,
                    };
                    match console.execute(&line, now, &mut ctx, &mut log) {
                        Outcome::Done => None,
                        Outcome::Restart(name) => Some((
                            true,
                            heapless::String::<32>::try_from(name).unwrap_or_default(),
                        )),
                        Outcome::Command(args) => {
                            if !target.command(hw, &args, now, &mut log) {
                                console::error(&mut log, "unknown command (try help)");
                            }
                            None
                        }
                    }
                };
                if let Some((_, name)) = outcome {
                    if name == Target::DEVICE || name == "all" {
                        target.begin(hw, now, &mut log);
                        console::ok(&mut log, "restarted");
                    } else {
                        console::error(&mut log, "no such device");
                    }
                }
            }

            target.poll(hw, now, &mut log, console.data_logging_enabled());

            if health_timer.ready(now) {
                health.report(&[(Target::DEVICE, target.health())], now, &mut log);
                let dropped = usb::dropped_lines();
                if dropped > 0 {
                    let mut l = LogLine::start("#dropped", now);
                    l.u(dropped);
                    log.line(&mut l);
                }
            }
            Mono::delay(1.millis()).await;
        }
    }
}
