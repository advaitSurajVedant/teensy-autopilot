//! On-board test firmware: runs every part's tests on the Teensy and prints one
//! line per test. `python tools/test.py <part> --board` uploads it, runs the tests
//! and prints a table; you never need to talk to it by hand.
//!
//! What it runs (see autopilot/src/testkit):
//! * logic tests of every part (`autopilot::ALL_TESTS`): same code as `cargo test`,
//!   but on the real CPU, so you also get the run time of each test;
//! * on_board tests: drivers with the real sensors, plus the firmware's own
//!   hardware glue (`firmware::FIRMWARE_TESTS`: clock, servo PWM).
//!
//! Console (USB serial, 115200, one command per line):
//!
//! ```text
//! run [filter] [logic|board]    run the tests whose part or name contains `filter`
//! list [filter] [logic|board]   list them without running
//! hello                         #hello,selftest,rust,<version>
//! ```
//!
//! Output lines are described in `autopilot/src/testkit/runner.rs`.
#![no_std]
#![no_main]

#[rtic::app(device = teensy4_bsp, peripherals = true, dispatchers = [KPP])]
mod app {
    use autopilot::core::{LogLine, LogOutput};
    use autopilot::services::console::{self, Console, FirmwareInfo};
    use autopilot::testkit::runner::{self, Kinds};
    use autopilot::testkit::Board;
    use embedded_hal::i2c::I2c;
    use firmware::platform::{clock, i2c::SensorBus, servo_pwm, uart, usb};
    use firmware::{board, build_info};
    use rtic_monotonics::systick::prelude::*;
    use teensy4_bsp::hal::gpio::Output;

    systick_monotonic!(Mono, 1000);

    /// The peripherals the on_board tests use.
    pub struct Hw {
        i2c: SensorBus,
        gps: uart::UartPort,
        radio: uart::UartPort,
        xshut: Output,
    }

    /// Record the physical pad level as well as the requested reset state.
    /// This distinguishes a pin/configuration fault from a missing I2C sensor.
    struct ResetPin<'a>(&'a mut Output);
    impl embedded_hal::digital::ErrorType for ResetPin<'_> {
        type Error = core::convert::Infallible;
    }
    impl embedded_hal::digital::OutputPin for ResetPin<'_> {
        fn set_low(&mut self) -> Result<(), Self::Error> {
            self.0.clear();
            self.report(false);
            Ok(())
        }
        fn set_high(&mut self) -> Result<(), Self::Error> {
            self.0.set();
            self.report(true);
            Ok(())
        }
    }
    impl ResetPin<'_> {
        fn report(&self, requested: bool) {
            clock::delay_us(2); // allow the pad to settle before sampling PSR
            let mut line = LogLine::start("#xshut", clock::now());
            line.b(requested).b(self.0.is_pad_high());
            usb::UsbLog.line(&mut line);
        }
    }

    #[shared]
    struct Shared {}

    #[local]
    struct Local {
        hw: Hw,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        let mut core = cx.core;
        let b = board::init(cx.device, 400, 9600, 460_800);
        Mono::start(core.SYST, teensy4_bsp::board::ARM_FREQUENCY);
        // The CPU's cycle counter: an independent clock for the clock tests.
        core.DCB.enable_trace();
        core.DWT.enable_cycle_counter();
        usb::install(usb::UsbSerial::new(b.usb));
        let gps = uart::install(uart::Port::Gps, b.gps_uart);
        let radio = uart::install(uart::Port::Radio, b.radio_uart);
        servo_pwm::install(servo_pwm::ServoPwm::new(b.servo_pins, b.pit, 50)); // all off
        b.led.set();
        let hw = Hw {
            i2c: b.i2c,
            gps,
            radio,
            xshut: b.xshut,
        };
        selftest::spawn().ok();
        (Shared {}, Local { hw })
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

    /// USB output that waits for room instead of dropping lines: tests print
    /// faster than USB sends, and every line matters here.
    struct WaitingLog;
    impl LogOutput for WaitingLog {
        fn write_str(&mut self, text: &str) {
            let start = clock::now_us();
            while usb::tx_free() < text.len() && clock::now_us() - start < 500_000 {
                usb::on_interrupt();
            }
            usb::UsbLog.write_str(text);
        }
    }

    #[task(local = [hw], priority = 1)]
    async fn selftest(cx: selftest::Context) {
        let Hw { i2c, gps, radio, xshut } = cx.local.hw;
        let info = FirmwareInfo {
            name: "selftest",
            language: "rust",
            version: build_info::VERSION,
        };
        let mut console = Console::new(info);
        let mut log = WaitingLog;

        // One I2C transfer on the real bus, in the shape the tests use.
        let mut reported_i2c_errors = 0;
        let mut transfer = |addr: u8, w: &[u8], r: &mut [u8]| -> bool {
            let result = match (w.is_empty(), r.is_empty()) {
                (_, true) => i2c.write(addr, w),
                (true, false) => i2c.read(addr, r),
                (false, false) => i2c.write_read(addr, w, r),
            };
            if let Err(status) = result {
                // Preserve the controller's diagnosis; Board's fake-compatible
                // bus adapter otherwise only exposes a boolean NACK.
                if reported_i2c_errors < 5 {
                    let mut line = LogLine::start("#i2c_error", clock::now());
                    line.u(addr as u32).u(status.bits());
                    usb::UsbLog.line(&mut line);
                    reported_i2c_errors += 1;
                }
            }
            result.is_ok()
        };
        let mut reset = ResetPin(xshut);
        let mut board = Board::new(&mut transfer, gps, radio, &mut reset, &clock::now);
        let parts = [autopilot::ALL_TESTS, firmware::FIRMWARE_TESTS];

        Mono::delay(1500.millis()).await; // let the PC open the port
        console.print_hello(&mut log);

        loop {
            usb::on_interrupt();
            while let Some(b) = usb::read() {
                let Some(line) = console.feed(b) else {
                    continue;
                };
                let mut words = line.split_whitespace();
                let command = words.next().unwrap_or("");
                let filter = words.next().unwrap_or("all");
                let kinds = Kinds::parse(words.next().unwrap_or(""));
                match command {
                    "run" => {
                        runner::run(&parts, filter, kinds, Some(&mut board), clock::now, &mut log);
                    }
                    "list" => {
                        runner::list(&parts, filter, kinds, clock::now(), &mut log);
                        console::ok(&mut log, "listed");
                    }
                    "hello" => console.print_hello(&mut log),
                    _ => console::error(&mut log, "commands: run [filter] [logic|board], list, hello"),
                }
            }
            Mono::delay(1.millis()).await;
        }
    }
}
