//! The SD card task: writes the log queue to LOGnnnn.CSV, saves PARAMS.TXT on
//! request, reports card stats once a second.

use autopilot::core::{Duration, LogLine, Periodic};
use firmware::platform::clock;
use rtic::Mutex;

use crate::app::sd_task::Context;
use crate::flight::sleep;

const POLL: Duration = Duration::from_ms(20);
const FLUSH_EVERY: Duration = Duration::from_secs(1);
const RETRY_EVERY: Duration = Duration::from_secs(5);

pub async fn sd_task(mut cx: Context<'_>) {
    let sd = cx.local.sd;
    let opened = sd.begin();
    let mut active = true;
    if opened { write_header(sd); }
    let (report, applied) = (&cx.local.boot_report, *cx.local.boot_applied);
    cx.shared.logs.lock(|logs| {
        logs.push_meta(report.text.as_bytes()); // PARAMS.TXT warnings, if any
        let mut l = LogLine::start("#params_loaded", clock::now());
        l.u(applied);
        logs.push_meta(l.finish());
        push_diag(logs, sd);
        if opened {
            let mut l = LogLine::start("#sd_file", clock::now());
            l.s(sd.file_name());
            logs.push_meta(l.finish());
        }
    });
    let mut stats = Periodic::new(Duration::from_secs(1));
    let mut retry = Periodic::new(RETRY_EVERY);

    loop {
        let now = clock::now();
        let command = cx.shared.requests.lock(|r| r.sd_command.take());
        if command == Some(2) {
            cx.shared.logs.lock(|logs| logs.sd_paused = true);
        }
        let mut chunk = [0u8; 1024];
        loop {
            let n = cx.shared.logs.lock(|logs| logs.pop_sd(&mut chunk));
            if n == 0 {
                break;
            }
            sd.write(&chunk[..n]);
        }
        sd.flush_if_due(now, FLUSH_EVERY);
        if let Some(command) = command {
            let mut result = LogLine::start("#sd_result", now);
            match command {
                1 => {
                    let ok = if active && sd.ok() { true } else {
                        let ok = sd.begin();
                        if ok { write_header(sd); }
                        ok
                    };
                    active = true;
                    cx.shared.logs.lock(|logs| logs.sd_paused = false);
                    result.s("start").b(ok).s(sd.file_name());
                }
                2 => { active = false; result.s("stop").b(sd.stop()).s(sd.file_name()); }
                3 => {
                    let (ok, bytes) = if active { (false, 0) } else { sd.verify() };
                    result.s("verify").b(ok).u(bytes).s(sd.file_name());
                }
                _ => { result.s("status").b(sd.ok()).s(sd.file_name()).b(active); }
            }
            cx.shared.logs.lock(|logs| {
                if command == 4 {
                    push_diag(logs, sd);
                }
                logs.push_meta(result.finish())
            });
        }
        if active && !sd.ok() && retry.ready(now) {
            if sd.begin() { write_header(sd); }
        }
        if cx
            .shared
            .requests
            .lock(|r| core::mem::take(&mut r.save_params))
        {
            // Copy first: the control loop reads the settings too, and it must not wait for the card.
            let values = cx.shared.settings.lock(|s| s.values);
            let ok = sd.save_params(&values);
            let mut l = LogLine::start("#params_saved", now);
            l.b(ok);
            cx.shared.logs.lock(|logs| logs.push_meta(l.finish()));
        }
        if stats.ready(now) {
            let mut s = sd.take_stats(now);
            cx.shared.logs.lock(|logs| {
                s.dropped = logs.sd_dropped;
                logs.push_data(s.log().finish());
            });
        }
        sleep(POLL).await;
    }
}

/// Every new file is independently interpretable, including after `sd start`.
fn write_header(sd: &mut firmware::platform::sd::SdLogger) {
    sd.write(b"#hello,sdlog,rust\n");
    for &(stream, fields) in crate::flight::logging::SCHEMAS {
        let mut line = LogLine::new();
        line.raw("#schema,").raw(stream).raw(",t_us,").raw(fields);
        sd.write(line.finish().as_bytes());
    }
    sd.write(b"#schema,health,t_us,device,state,ok,errors,rate_hz\n");
}

/// "#sd_diag,card_mb=.. type=.. bus=sdio4 clock_khz=.. mounted" (or why it failed),
/// so the dashboard can show which driver and card the logger is using.
fn push_diag(logs: &mut crate::flight::logging::LogRouter, sd: &firmware::platform::sd::SdLogger) {
    let mut l = LogLine::new();
    l.raw("#sd_diag,").raw(sd.diagnostic.as_str());
    logs.push_meta(l.finish());
}
