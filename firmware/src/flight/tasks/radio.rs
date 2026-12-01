//! The ELRS radio UART task: RC in, MAVLink telemetry and parameter protocol.

use autopilot::core::{Duration, Periodic};
use autopilot::drivers::radio::Radio;
use autopilot::drivers::{ByteStream, DeviceInfo};
use autopilot::messages::Sample;
use autopilot::services::telemetry::Telemetry;
use firmware::platform::clock;
use rtic::Mutex;

use crate::app::radio::Context;
use crate::flight::devices::Dev;
use crate::flight::logging;
use crate::flight::sleep;

const POLL: Duration = Duration::from_ms(2);
/// RC counts as "ok" for SYS_STATUS if a frame arrived this recently.
const RC_RECENT: Duration = Duration::from_secs(1);

pub async fn radio(mut cx: Context<'_>) {
    let uart = cx.local.radio_uart;
    let mut radio = Radio::new();
    let mut telemetry = Telemetry::default();
    let mut seen = 0;
    let mut settings = cx
        .shared
        .settings
        .lock(|s| s.if_changed(&mut seen))
        .unwrap_or_default();
    radio.configure(&settings.radio);
    radio.begin(uart, clock::now());
    let mut stats = Periodic::new(Duration::from_secs(1));
    let mut rc_log = Periodic::every_hz(settings.system.log_rc_hz);

    loop {
        let now = clock::now();
        if let Some(s) = cx.shared.settings.lock(|s| s.if_changed(&mut seen)) {
            settings = s;
            radio.configure(&s.radio); // baud / ids apply at the next restart
            rc_log.set_period(Duration::from_hz(s.system.log_rc_hz));
        }
        if cx.shared.requests.lock(|r| r.take_restart(Dev::Radio)) {
            radio.begin(uart, now);
            cx.shared.rc.lock(|rc| *rc = None);
        }

        // Incoming: RC, and ground-station requests (parameters, arm/disarm).
        let mut budget = 0;
        while let Some(frame) = radio.poll(uart, now, &mut budget) {
            let request = cx
                .shared
                .settings
                .lock(|s| telemetry.on_frame(&frame, &mut radio, uart, s));
            if let Some(e) = request {
                cx.shared.events.lock(|q| q.push_back(e).ok());
            }
        }
        radio.update_health(now);
        if let Some(rc) = radio.slot.take() {
            cx.shared.rc.lock(|r| *r = Some(rc));
        }

        // Outgoing telemetry.
        let rc_ok = radio.last_rc().is_some_and(|t| now - t < RC_RECENT);
        let sensor_bits = cx.shared.health.lock(|h| {
            h.set(Dev::Radio, *radio.health());
            h.sensor_bits(rc_ok)
        });
        let v = cx.shared.vehicle.lock(|v| *v);
        cx.shared.settings.lock(|s| {
            telemetry.tick(
                now,
                &settings.telemetry,
                &mut radio,
                uart,
                s,
                &v.vehicle,
                &v.status,
                sensor_bits,
            )
        });

        let rc_line = if rc_log.ready(now) {
            radio.take_log_line()
        } else {
            None
        };
        let (stats_line, port_line) = if stats.ready(now) {
            (
                Some(radio.stats(now).log()),
                Some(uart.stats().log(uart.name(), now)),
            )
        } else {
            (None, None)
        };
        cx.shared.logs.lock(|logs| {
            for l in [rc_line, stats_line, port_line].into_iter().flatten() {
                logging::data(logs, l);
            }
        });
        sleep(POLL).await;
    }
}
