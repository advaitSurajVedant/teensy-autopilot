//! The USB task: console commands in, log lines out, health report once a second.

use autopilot::core::{Duration, Periodic};
use autopilot::services::console::{Console, Context as ConsoleContext, FirmwareInfo};
use autopilot::services::health_report::HealthReporter;
use firmware::build_info;
use firmware::platform::{clock, usb};
use rtic::mutex::prelude::*;

use crate::app::console_task::Context;
use crate::flight::commands::{Command, HELP};
use crate::flight::logging::SCHEMAS;
use crate::flight::settings::NoParams;
use crate::flight::sleep;

const POLL: Duration = Duration::from_ms(5);

pub async fn console_task(mut cx: Context<'_>) {
    let mut console = Console::new(FirmwareInfo {
        name: "flight",
        language: "rust",
        version: build_info::VERSION,
    });
    let mut health = HealthReporter::default();
    let mut health_timer = Periodic::new(Duration::from_secs(1));
    sleep(Duration::from_secs(1)).await; // give the host time to open the port
    cx.shared.logs.lock(|logs| {
        console.print_hello(logs);
        let ctx = ConsoleContext {
            params: &mut NoParams,
            devices: &[],
            schemas: SCHEMAS,
            help: HELP,
        };
        console.print_schema(&ctx, logs);
    });

    loop {
        let now = clock::now();
        usb::on_interrupt();
        while let Some(b) = usb::read() {
            let Some(line) = console.feed(b) else {
                continue;
            };
            let devices = cx.shared.health.lock(|h| h.snapshot());
            let command = (&mut cx.shared.settings, &mut cx.shared.logs).lock(|s, logs| {
                let mut ctx = ConsoleContext {
                    params: s,
                    devices: &devices,
                    schemas: SCHEMAS,
                    help: HELP,
                };
                Command::from_outcome(console.execute(&line, now, &mut ctx, logs))
            });
            if let Some(c) = command {
                let mode = cx.shared.vehicle.lock(|v| v.mode);
                let console_arm = cx
                    .shared
                    .settings
                    .lock(|s| s.values.autopilot.system.console_arm != 0);
                let (events, requests, logs) = (
                    &mut cx.shared.events,
                    &mut cx.shared.requests,
                    &mut cx.shared.logs,
                );
                logs.lock(|logs| c.run(now, mode, console_arm, logs, events, requests));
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
        drain_to_usb(&mut cx.shared.logs);
        sleep(POLL).await;
    }
}

/// Moves queued log lines to the USB serial port.
fn drain_to_usb(logs: &mut impl rtic::Mutex<T = crate::flight::logging::LogRouter>) {
    use autopilot::core::LogOutput;
    let mut chunk = [0u8; 512];
    loop {
        let n = logs.lock(|logs| logs.pop_usb(&mut chunk));
        if n == 0 {
            break;
        }
        usb::UsbLog.write_str(core::str::from_utf8(&chunk[..n]).unwrap_or(""));
    }
}
