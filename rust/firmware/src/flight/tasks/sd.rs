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
    let (report, applied) = (&cx.local.boot_report, *cx.local.boot_applied);
    cx.shared.logs.lock(|logs| {
        logs.push_meta(report.text.as_bytes()); // PARAMS.TXT warnings, if any
        let mut l = LogLine::start("#params_loaded", clock::now());
        l.u(applied);
        logs.push_meta(l.finish());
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
        let mut chunk = [0u8; 1024];
        loop {
            let n = cx.shared.logs.lock(|logs| logs.pop_sd(&mut chunk));
            if n == 0 {
                break;
            }
            sd.write(&chunk[..n]);
        }
        sd.flush_if_due(now, FLUSH_EVERY);
        if !sd.ok() && retry.ready(now) {
            sd.begin();
        }
        if cx
            .shared
            .requests
            .lock(|r| core::mem::take(&mut r.save_params))
        {
            let ok = cx.shared.settings.lock(|s| sd.save_params(s));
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
