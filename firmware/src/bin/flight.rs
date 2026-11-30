//! FLIGHT FIRMWARE: what runs on the Teensy. This file is the schedule: which
//! tasks exist, how urgent each is, and what data they share. Each task's loop
//! is in `flight/tasks/<name>.rs`; the autopilot itself is `Autopilot::step`
//! in the autopilot crate (`autopilot/src/app/autopilot.rs`).
//!
//! RTIC runs tasks on interrupt priorities (higher = more urgent, preempts lower):
//!
//! | task | prio | runs | owns | file |
//! |---|---|---|---|---|
//! | PIT irq | 5 | every servo edge | servo pins | `platform/servo_pwm.rs` |
//! | UART irqs | 4 | every byte | UART buffers | `platform/uart.rs` |
//! | USB irq | 3 | on USB events | USB stack | `platform/usb.rs` |
//! | **control** | 3 | sys.loop_hz (100 Hz) | the autopilot, servo pulses | `tasks/control.rs` |
//! | sensors | 2 | when an I2C device is due | I2C bus + its 4 devices | `tasks/sensors.rs` |
//! | radio | 2 | every 2 ms | ELRS UART, telemetry | `tasks/radio.rs` |
//! | gps | 2 | every 10 ms | GPS UART | `tasks/gps.rs` |
//! | console | 1 | every 5 ms | USB console, log output, health | `tasks/console.rs` |
//! | sd | 1 | every 20 ms | SD card | `tasks/sd.rs` |
//!
//! Tasks share data only through the `#[shared]` resources below (RTIC locks them).
#![no_std]
#![no_main]

#[path = "../flight/mod.rs"]
mod flight;

#[rtic::app(device = teensy4_bsp, peripherals = true, dispatchers = [KPP, GPT1, GPT2])]
mod app {
    use autopilot::core::Instant;
    use autopilot::estimation::SensorInputs;
    use autopilot::messages::RcSample;
    use firmware::board;
    use firmware::platform::sd::SdLogger;
    use firmware::platform::{clock, servo_pwm, uart, usb};

    use crate::flight::devices::{DeviceTable, Requests};
    use crate::flight::io::{EventQueue, VehicleSnapshot};
    use crate::flight::logging::{Collect, LogRouter};
    use crate::flight::settings::{Settings, SettingsStore};
    use crate::flight::tasks::console::console_task;
    use crate::flight::tasks::control::control;
    use crate::flight::tasks::gps::gps;
    use crate::flight::tasks::radio::radio;
    use crate::flight::tasks::sd::sd_task;
    use crate::flight::tasks::sensors::{sensors, I2cBus, I2cSensors};
    use crate::flight::Mono;

    #[shared]
    struct Shared {
        /// Every parameter (console, MAVLink and PARAMS.TXT change it).
        settings: SettingsStore,
        /// Latest sample of every sensor (sensors + gps tasks write, control reads).
        sensors: SensorInputs,
        /// Latest RC sample (radio writes, control reads).
        rc: Option<RcSample>,
        /// Arm/disarm requests (console + radio write, control reads).
        events: EventQueue,
        /// What the control task decided (control writes, telemetry + console read).
        vehicle: VehicleSnapshot,
        /// Health of every device (owners write, console + telemetry read).
        health: DeviceTable,
        /// Console -> owner tasks: restart a device, save params, scan I2C.
        requests: Requests,
        /// Log lines on their way to USB and SD.
        logs: LogRouter,
    }

    #[local]
    struct Local {
        i2c: I2cBus,
        i2c_sensors: I2cSensors,
        gps_uart: uart::UartPort,
        radio_uart: uart::UartPort,
        sd: SdLogger,
        boot_report: Collect,
        boot_applied: u32,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        // PARAMS.TXT is read before the buses are set up, so reboot-only
        // params from the card (i2c.hz, radio.baud, ...) take effect.
        let (b, (sd, store, boot_report, boot_applied)) = board::init_with(cx.device, |pins| {
            let mut store = SettingsStore::new(Settings::default());
            let mut sd = SdLogger::new(pins);
            let mut report = Collect::default();
            let applied = sd.load_params(&mut store, &mut report);
            let v = &store.values;
            let buses = board::Buses {
                i2c_khz: (v.system.i2c_hz / 1000) as u32,
                gps_baud: 9600,
                radio_baud: v.radio.baud as u32,
            };
            ((sd, store, report, applied), buses)
        });
        Mono::start(cx.core.SYST, teensy4_bsp::board::ARM_FREQUENCY);
        usb::install(usb::UsbSerial::new(b.usb));
        let gps_uart = uart::install(uart::Port::Gps, b.gps_uart);
        let radio_uart = uart::install(uart::Port::Radio, b.radio_uart);
        // Outputs exist but stay off until the control task says otherwise.
        let pwm_hz = store.values.system.pwm_rate_hz as u32;
        servo_pwm::install(servo_pwm::ServoPwm::new(b.servo_pins, b.pit, pwm_hz));
        b.led.set();

        control::spawn().ok();
        sensors::spawn().ok();
        radio::spawn().ok();
        gps::spawn().ok();
        console_task::spawn().ok();
        sd_task::spawn().ok();

        let shared = Shared {
            settings: store,
            sensors: SensorInputs::default(),
            rc: None,
            events: EventQueue::new(),
            vehicle: VehicleSnapshot::default(),
            health: DeviceTable::default(),
            requests: Requests::default(),
            logs: LogRouter::default(),
        };
        let local = Local {
            i2c: I2cBus::new(b.i2c, clock::now as fn() -> Instant),
            i2c_sensors: I2cSensors::new(b.xshut),
            gps_uart,
            radio_uart,
            sd,
            boot_report,
            boot_applied,
        };
        (shared, local)
    }

    // ---------------------------------------------------------------- interrupts
    #[task(binds = PIT, priority = 5)]
    fn pwm_irq(_: pwm_irq::Context) {
        servo_pwm::on_interrupt();
    }
    #[task(binds = LPUART6, priority = 4)]
    fn gps_irq(_: gps_irq::Context) {
        uart::on_interrupt(uart::Port::Gps);
    }
    #[task(binds = LPUART4, priority = 4)]
    fn radio_irq(_: radio_irq::Context) {
        uart::on_interrupt(uart::Port::Radio);
    }
    #[task(binds = USB_OTG1, priority = 3)]
    fn usb_irq(_: usb_irq::Context) {
        usb::on_interrupt();
    }

    // ---------------------------------------------------------------- tasks
    extern "Rust" {
        #[task(shared = [settings, sensors, rc, events, vehicle, logs], priority = 3)]
        async fn control(cx: control::Context);

        #[task(shared = [settings, sensors, health, requests, logs], local = [i2c, i2c_sensors], priority = 2)]
        async fn sensors(cx: sensors::Context);

        #[task(shared = [settings, rc, events, vehicle, health, requests, logs], local = [radio_uart], priority = 2)]
        async fn radio(cx: radio::Context);

        #[task(shared = [settings, sensors, health, requests, logs], local = [gps_uart], priority = 2)]
        async fn gps(cx: gps::Context);

        #[task(shared = [settings, events, vehicle, health, requests, logs], priority = 1)]
        async fn console_task(cx: console_task::Context);

        #[task(shared = [settings, requests, logs], local = [sd, boot_report, boot_applied], priority = 1)]
        async fn sd_task(cx: sd_task::Context);
    }
}
