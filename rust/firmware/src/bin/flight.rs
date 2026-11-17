//! Flight firmware (RTIC). Same task layout and behaviour as the C++/FreeRTOS
//! branch. RTIC runs tasks on interrupt priorities (higher number = more urgent):
//!
//! | task      | prio | rate          | owns |
//! |-----------|------|---------------|------|
//! | PIT irq   | 5    | servo edges   | servo pins |
//! | UART irqs | 4    | per byte      | UART buffers |
//! | USB irq   | 3    | on USB events | USB stack |
//! | control   | 3    | sys.loop_hz   | FlightCore, servo pulses |
//! | sensors   | 2    | every 2 ms    | I2C bus: BNO085, MS5611, MS4525DO, VL53L1X |
//! | radio     | 2    | every 2 ms    | ELRS UART: MAVLink in/out, telemetry |
//! | gps       | 2    | every 10 ms   | GPS UART |
//! | console   | 1    | every 5 ms    | USB console, log lines to USB, health report |
//! | sd        | 1    | when data     | SD card: LOGnnnn.CSV, PARAMS.TXT |
//!
//! Tasks share data only through the `#[shared]` resources below (RTIC locks).
#![no_std]
#![no_main]

#[path = "../flight/mod.rs"]
mod flight;

#[rtic::app(device = teensy4_bsp, peripherals = true, dispatchers = [KPP, GPT1, GPT2])]
mod app {
    use autopilot::algorithms::estimator::SensorInputs;
    use autopilot::core::{elapsed, LogLine, LogOutput, Periodic};
    use autopilot::drivers::bno085::Bno085;
    use autopilot::drivers::gps::Gps;
    use autopilot::drivers::ms4525do::Ms4525do;
    use autopilot::drivers::ms5611::Ms5611;
    use autopilot::drivers::radio::Radio;
    use autopilot::drivers::vl53l1x::Vl53l1x;
    use autopilot::drivers::DeviceInfo;
    use autopilot::flight_core::{FlightCore, Output};
    use autopilot::messages::{ControlStatus, RcSample, Sample, VehicleState};
    use autopilot::services::console::{Console, Context, FirmwareInfo, Outcome};
    use autopilot::services::health_report::HealthReporter;
    use autopilot::services::telemetry::Telemetry;
    use autopilot::state_machine::{Event, FlightState};
    use firmware::platform::sd::SdLogger;
    use firmware::platform::{clock, i2c::SensorBus, servo_pwm, uart, usb};
    use firmware::{board, build_info};
    use heapless::Deque;
    use rtic_monotonics::systick::prelude::*;
    use teensy4_bsp::hal::gpio::Output as Pin;

    use crate::flight::{Devices, LogRouter, Settings, SettingsStore};

    systick_monotonic!(Mono, 1000);

    #[shared]
    struct Shared {
        settings: SettingsStore,
        inputs: SensorInputs,
        health: Devices,
        rc: Option<RcSample>,
        vehicle: (VehicleState, ControlStatus, FlightState),
        requests: Deque<Event, 8>,
        logs: LogRouter,
        save_params: bool,
        restart: [bool; 6],
    }

    #[local]
    struct Local {
        i2c: SensorBus,
        xshut: Pin,
        gps_uart: uart::UartPort,
        radio_uart: uart::UartPort,
        sd: SdLogger,
        boot_report: crate::flight::Collect,
        boot_applied: u32,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        // PARAMS.TXT is read before the buses are configured, so reboot-only
        // params from the card (i2c.hz, radio.baud, ...) take effect.
        let (b, (sd, store, boot_report, boot_applied)) = board::init_with(|pins| {
            let mut store = SettingsStore::new(Settings::default());
            let mut sd = SdLogger::new(pins);
            let mut report = crate::flight::Collect::default();
            let applied = sd.load_params(&mut store, &mut report);
            let v = &store.values;
            let buses = board::Buses {
                i2c_khz: (v.system.i2c_hz / 1000) as u32,
                gps_baud: 9600,
                radio_baud: v.radio.baud as u32,
            };
            ((sd, store, report, applied), buses)
        });
        let settings = store.values;
        Mono::start(cx.core.SYST, teensy4_bsp::board::ARM_FREQUENCY);
        usb::install(usb::UsbSerial::new(b.usb));
        let gps_uart = uart::install(uart::Port::Gps, b.gps_uart);
        let radio_uart = uart::install(uart::Port::Radio, b.radio_uart);
        // Outputs exist but are all off until the control task decides otherwise.
        servo_pwm::install(servo_pwm::ServoPwm::new(
            b.servo_pins,
            b.pit,
            settings.system.pwm_rate_hz as u32,
        ));
        b.led.set();

        sd_task::spawn().ok();
        control::spawn().ok();
        sensors::spawn().ok();
        radio::spawn().ok();
        gps::spawn().ok();
        console_task::spawn().ok();

        (
            Shared {
                settings: store,
                inputs: SensorInputs::default(),
                health: Devices::default(),
                rc: None,
                vehicle: Default::default(),
                requests: Deque::new(),
                logs: LogRouter::default(),
                save_params: false,
                restart: [false; 6],
            },
            Local {
                i2c: b.i2c,
                xshut: b.xshut,
                gps_uart,
                radio_uart,
                sd,
                boot_report,
                boot_applied,
            },
        )
    }

    // ------------------------------------------------------------ interrupts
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

    // ------------------------------------------------------------ control
    #[task(shared = [settings, inputs, health, rc, vehicle, requests, logs], priority = 3)]
    async fn control(mut cx: control::Context) {
        let mut core = FlightCore::new();
        let mut out = Output::default();
        let mut cfg = cx.shared.settings.lock(|s| s.values);
        let mut generation = 0;
        let period = (1000 / cfg.flight.system.loop_hz.max(1)) as u32;
        let mut log_timer = Periodic::new(if cfg.system.log_ctrl_hz > 0 {
            1000 / cfg.system.log_ctrl_hz as u32
        } else {
            0
        });
        let mut missed = 0u32;
        let mut next = Mono::now();
        loop {
            let now = clock::now_ms();
            let start = clock::now_us();
            cx.shared.settings.lock(|s| {
                if s.generation != generation {
                    generation = s.generation;
                    cfg = s.values;
                }
            });
            cx.shared.requests.lock(|q| {
                while let Some(e) = q.pop_front() {
                    core.request(e);
                }
            });
            let input = cx.shared.inputs.lock(|i| *i);
            let rc = cx.shared.rc.lock(|r| *r);
            let rc_age = rc.map_or(u32::MAX, |r| elapsed(now, r.t_ms));

            core.step(
                &cfg.flight,
                &input,
                &rc.unwrap_or_default(),
                rc_age,
                now,
                &mut out,
            );
            servo_pwm::write_all(&out.pulses);

            out.status.loop_us = (clock::now_us() - start) as u32;
            out.status.missed = missed;
            let state = core.state();
            cx.shared
                .vehicle
                .lock(|v| *v = (out.state, out.status, state));

            let log_now = log_timer.ready(now);
            cx.shared.logs.lock(|logs| {
                for change in &out.changes {
                    logs.push_meta(change.log(now).finish());
                }
                if log_now {
                    logs.push_data(out.state.log().finish());
                    logs.push_data(out.status.log(state.as_str()).finish());
                    let mut l = LogLine::start("pwm", now);
                    for p in out.pulses {
                        l.u(p as u32);
                    }
                    logs.push_data(l.finish());
                }
            });

            next += period.millis();
            let now_tick = Mono::now();
            if now_tick > next {
                missed += 1;
                next = now_tick; // late: skip, don't burst
            }
            Mono::delay_until(next).await;
        }
    }

    // ------------------------------------------------------------ sensors (I2C)
    #[task(shared = [settings, inputs, health, logs, restart], local = [i2c, xshut], priority = 2)]
    async fn sensors(mut cx: sensors::Context) {
        let sensors::LocalResources { i2c, xshut, .. } = cx.local;
        let mut cfg = cx.shared.settings.lock(|s| s.values);
        let mut generation = 0;
        let (mut imu, mut baro, mut air, mut range) = (
            Bno085::new(),
            Ms5611::new(),
            Ms4525do::new(),
            Vl53l1x::new(),
        );
        let now = clock::now_ms();
        imu.begin(&cfg.imu, now);
        baro.begin(&cfg.baro, now);
        air.begin(&cfg.air, now);
        range.begin(xshut, now);
        loop {
            let now = clock::now_ms();
            cx.shared.settings.lock(|s| {
                if s.generation != generation {
                    generation = s.generation;
                    cfg = s.values;
                }
            });
            let restart = cx.shared.restart.lock(|r| {
                let mine = [r[0], r[1], r[2], r[3]];
                r[..4].fill(false);
                mine
            });
            if restart[0] {
                imu.begin(&cfg.imu, now);
            }
            if restart[1] {
                baro.begin(&cfg.baro, now);
            }
            if restart[2] {
                air.begin(&cfg.air, now);
            }
            if restart[3] {
                range.begin(xshut, now);
            }

            imu.poll(i2c, &cfg.imu, now);
            baro.poll(i2c, &cfg.baro, now);
            air.poll(i2c, &cfg.air, now);
            range.poll(i2c, xshut, &cfg.range, now);
            imu.update_health(now);
            baro.update_health(now);
            air.update_health(now);
            range.update_health(now);

            let baro_fresh = baro.slot.take().is_some();
            cx.shared.inputs.lock(|i| {
                i.imu = *imu.slot.latest();
                i.imu_ok = imu.health().ok();
                i.baro = *baro.slot.latest();
                i.baro_ok = baro.health().ok();
                i.baro_fresh = baro_fresh;
                i.air = *air.slot.latest();
                i.air_ok = air.health().ok();
                i.range = *range.slot.latest();
                i.range_ok = range.health().ok();
            });
            cx.shared.health.lock(|h| {
                h.set(0, *imu.health());
                h.set(1, *baro.health());
                h.set(2, *air.health());
                h.set(3, *range.health());
            });
            let lines = [
                imu.take_log_line(),
                baro.take_log_line(),
                air.take_log_line(),
                range.take_log_line(),
            ];
            cx.shared.logs.lock(|logs| {
                for mut l in lines.into_iter().flatten() {
                    logs.push_data(l.finish());
                }
            });
            Mono::delay(2.millis()).await;
        }
    }

    // ------------------------------------------------------------ GPS
    #[task(shared = [settings, inputs, health, logs, restart], local = [gps_uart], priority = 2)]
    async fn gps(mut cx: gps::Context) {
        let uart = cx.local.gps_uart;
        let mut cfg = cx.shared.settings.lock(|s| s.values.gps);
        let mut gps = Gps::new();
        gps.begin(uart, &cfg, clock::now_ms());
        loop {
            let now = clock::now_ms();
            cfg = cx.shared.settings.lock(|s| s.values.gps);
            if cx.shared.restart.lock(|r| core::mem::take(&mut r[4])) {
                gps.begin(uart, &cfg, now);
            }
            gps.poll(uart, &cfg, now);
            gps.update_health(now);
            let sample = *gps.slot.latest();
            let ok = gps.health().ok();
            cx.shared.inputs.lock(|i| {
                i.gps = sample;
                i.gps_ok = ok;
            });
            cx.shared.health.lock(|h| h.set(4, *gps.health()));
            if let Some(mut l) = gps.take_log_line() {
                cx.shared.logs.lock(|logs| logs.push_data(l.finish()));
            }
            Mono::delay(10.millis()).await;
        }
    }

    // ------------------------------------------------------------ radio + telemetry
    #[task(shared = [settings, rc, health, vehicle, requests, logs, restart], local = [radio_uart], priority = 2)]
    async fn radio(mut cx: radio::Context) {
        let uart = cx.local.radio_uart;
        let mut radio = Radio::new();
        let mut telemetry = Telemetry::default();
        let cfg = cx.shared.settings.lock(|s| s.values.radio);
        radio.begin(uart, &cfg, clock::now_ms());
        let mut stats = Periodic::new(1000);
        let mut rc_log = Periodic::new(100);
        loop {
            let now = clock::now_ms();
            if cx.shared.restart.lock(|r| core::mem::take(&mut r[5])) {
                let cfg = cx.shared.settings.lock(|s| s.values.radio);
                radio.begin(uart, &cfg, now);
            }
            let (radio_cfg, tel_cfg, log_rc_hz) = cx.shared.settings.lock(|s| {
                (
                    s.values.radio,
                    s.values.telemetry,
                    s.values.system.log_rc_hz,
                )
            });
            let mut budget = 0;
            while let Some(frame) = radio.poll(uart, &radio_cfg, now, &mut budget) {
                let request = cx
                    .shared
                    .settings
                    .lock(|s| telemetry.on_frame(&frame, &mut radio, uart, s));
                if let Some(e) = request {
                    cx.shared.requests.lock(|q| q.push_back(e).ok());
                }
            }
            radio.update_health(now);
            if let Some(rc) = radio.slot.take() {
                cx.shared.rc.lock(|r| *r = Some(rc));
            }
            let health = cx.shared.health.lock(|h| {
                h.set(5, *radio.health());
                h.sensor_bits(radio.last_rc_ms().is_some_and(|t| elapsed(now, t) < 1000))
            });
            let (state, status, _) = cx.shared.vehicle.lock(|v| *v);
            cx.shared.settings.lock(|s| {
                telemetry.tick(now, &tel_cfg, &mut radio, uart, s, &state, &status, health)
            });

            rc_log.set_period(if log_rc_hz > 0 {
                1000 / log_rc_hz as u32
            } else {
                0
            });
            let rc_line = if rc_log.ready(now) {
                radio.take_log_line()
            } else {
                None
            };
            let stats_line = if stats.ready(now) {
                Some(radio.stats(now).log())
            } else {
                None
            };
            cx.shared.logs.lock(|logs| {
                for mut l in [rc_line, stats_line].into_iter().flatten() {
                    logs.push_data(l.finish());
                }
            });
            Mono::delay(2.millis()).await;
        }
    }

    // ------------------------------------------------------------ USB console
    #[task(shared = [settings, health, vehicle, requests, logs, save_params, restart], priority = 1)]
    async fn console_task(mut cx: console_task::Context) {
        let info = FirmwareInfo {
            name: "flight",
            language: "rust",
            version: build_info::VERSION,
        };
        let mut console = Console::new(info);
        let mut health = HealthReporter::default();
        let mut health_timer = Periodic::new(1000);
        let schemas = crate::flight::SCHEMAS;
        let help = crate::flight::HELP;
        Mono::delay(1000.millis()).await;
        cx.shared.logs.lock(|logs| {
            console.print_hello(logs);
            let devices = [("", autopilot::core::Health::default()); 0];
            let mut dummy = crate::flight::NoParams;
            console.print_schema(
                &Context {
                    params: &mut dummy,
                    devices: &devices,
                    schemas,
                    help,
                },
                logs,
            );
        });
        loop {
            let now = clock::now_ms();
            usb::on_interrupt();
            while let Some(b) = usb::read() {
                let Some(line) = console.feed(b) else {
                    continue;
                };
                let devices = cx.shared.health.lock(|h| h.snapshot());
                let mut action: Option<crate::flight::ConsoleAction> = None;
                (&mut cx.shared.settings, &mut cx.shared.logs).lock(|s, logs| {
                    let mut ctx = Context {
                        params: s,
                        devices: &devices,
                        schemas,
                        help,
                    };
                    action = match console.execute(&line, now, &mut ctx, logs) {
                        Outcome::Done => None,
                        Outcome::Restart(name) => Some(crate::flight::ConsoleAction::restart(name)),
                        Outcome::Command(args) => {
                            Some(crate::flight::ConsoleAction::command(&args))
                        }
                    };
                });
                if let Some(a) = action {
                    let state = cx.shared.vehicle.lock(|v| v.2);
                    let console_arm = cx
                        .shared
                        .settings
                        .lock(|s| s.values.flight.system.console_arm != 0);
                    cx.shared.logs.lock(|logs| {
                        a.run(
                            now,
                            state,
                            console_arm,
                            logs,
                            &mut cx.shared.requests,
                            &mut cx.shared.save_params,
                            &mut cx.shared.restart,
                        )
                    });
                }
            }
            let log_sd = cx.shared.settings.lock(|s| s.values.system.log_sd != 0);
            cx.shared.logs.lock(|logs| {
                logs.usb_data = console.data_logging_enabled();
                logs.sd_enabled = log_sd;
            });
            if health_timer.ready(now) {
                let devices = cx.shared.health.lock(|h| h.snapshot());
                cx.shared.logs.lock(|logs| {
                    health.report(&devices, now, logs);
                    logs.report_drops(now);
                });
            }
            // Move queued lines to USB.
            let mut chunk = [0u8; 512];
            loop {
                let n = cx.shared.logs.lock(|logs| logs.pop_usb(&mut chunk));
                if n == 0 {
                    break;
                }
                usb::UsbLog.write_str(core::str::from_utf8(&chunk[..n]).unwrap_or(""));
            }
            Mono::delay(5.millis()).await;
        }
    }

    // ------------------------------------------------------------ SD card
    #[task(shared = [settings, logs, save_params], local = [sd, boot_report, boot_applied], priority = 1)]
    async fn sd_task(mut cx: sd_task::Context) {
        let sd = cx.local.sd;
        let report = &cx.local.boot_report;
        let applied = *cx.local.boot_applied;
        let opened = sd.begin();
        cx.shared.logs.lock(|logs| {
            logs.push_meta(report.text.as_bytes());
            let mut l = LogLine::start("#params_loaded", clock::now_ms());
            l.u(applied);
            logs.push_meta(l.finish());
            if opened {
                let mut l = LogLine::start("#sd_file", clock::now_ms());
                l.s(sd.file_name());
                logs.push_meta(l.finish());
            }
        });
        let mut stats = Periodic::new(1000);
        let mut retry = Periodic::new(5000);
        loop {
            let now = clock::now_ms();
            let mut chunk = [0u8; 1024];
            loop {
                let n = cx.shared.logs.lock(|logs| logs.pop_sd(&mut chunk));
                if n == 0 {
                    break;
                }
                sd.write(&chunk[..n]);
            }
            sd.flush_if_due(now, 1000);
            if !sd.ok() && retry.ready(now) {
                sd.begin();
            }
            if cx.shared.save_params.lock(|f| core::mem::take(f)) {
                let ok = cx.shared.settings.lock(|s| sd.save_params(s));
                let mut l = LogLine::start("#params_saved", now);
                l.b(ok);
                cx.shared.logs.lock(|logs| logs.push_meta(l.finish()));
            }
            if stats.ready(now) {
                let mut s = sd.take_stats(now);
                s.dropped = cx.shared.logs.lock(|logs| logs.sd_dropped);
                cx.shared.logs.lock(|logs| logs.push_data(s.log().finish()));
            }
            Mono::delay(20.millis()).await;
        }
    }
}
