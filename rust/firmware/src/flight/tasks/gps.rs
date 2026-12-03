//! The GPS UART task.

use autopilot::core::{Duration, Periodic};
use autopilot::drivers::gps::Gps;
use autopilot::drivers::{ByteStream, DeviceInfo};
use firmware::platform::clock;
use rtic::Mutex;

use crate::app::gps::Context;
use crate::flight::devices::Dev;
use crate::flight::logging;
use crate::flight::sleep;

const POLL: Duration = Duration::from_ms(10);

pub async fn gps(mut cx: Context<'_>) {
    let uart = cx.local.gps_uart;
    let mut gps = Gps::new();
    let mut seen = 0;
    if let Some(s) = cx.shared.settings.lock(|s| s.if_changed(&mut seen)) {
        gps.configure(&s.gps);
    }
    gps.begin(uart, clock::now());
    let mut port_report = Periodic::new(Duration::from_secs(1));

    loop {
        let now = clock::now();
        if let Some(s) = cx.shared.settings.lock(|s| s.if_changed(&mut seen)) {
            gps.configure(&s.gps); // applies at the next restart
        }
        if cx.shared.requests.lock(|r| r.take_restart(Dev::Gps)) {
            gps.begin(uart, now);
        }

        gps.poll(uart, now);
        gps.update_health(now);

        let (sample, ok) = (*gps.slot.latest(), gps.health().ok());
        cx.shared.sensors.lock(|i| {
            i.gps = sample;
            i.gps_ok = ok;
        });
        cx.shared.health.lock(|h| h.set(Dev::Gps, *gps.health()));
        let port = port_report
            .ready(now)
            .then(|| uart.stats().log(uart.name(), now));
        let line = gps.take_log_line();
        cx.shared.logs.lock(|logs| {
            for l in [line, port].into_iter().flatten() {
                logging::data(logs, l);
            }
        });
        sleep(POLL).await;
    }
}
