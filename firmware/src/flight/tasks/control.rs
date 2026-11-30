//! THE MAIN LOOP: runs one autopilot cycle every 1/sys.loop_hz.
//! Scheduling and data movement only; every decision is in `Autopilot::step`.

use autopilot::app::Autopilot;
use autopilot::core::{Duration, Periodic};
use firmware::platform::{clock, servo_pwm};
use rtic::Mutex;

use crate::app::control::Context;
use crate::flight::{io, sleep_until};

pub async fn control(mut cx: Context<'_>) {
    let mut autopilot = Autopilot::new();
    let mut seen = 0;
    let mut settings = cx
        .shared
        .settings
        .lock(|s| s.if_changed(&mut seen))
        .unwrap_or_default();
    let period = Duration::from_hz(settings.autopilot.system.loop_hz.max(1)); // REBOOT param
    let mut log_timer = Periodic::every_hz(settings.system.log_ctrl_hz);
    let mut missed = 0;
    let mut next = clock::now();

    loop {
        let now = clock::now();
        if let Some(s) = cx.shared.settings.lock(|s| s.if_changed(&mut seen)) {
            settings = s;
            log_timer.set_period(Duration::from_hz(s.system.log_ctrl_hz));
        }

        // read -> decide -> act -> tell everyone
        let input = io::read_inputs(
            &mut cx.shared.sensors,
            &mut cx.shared.rc,
            &mut cx.shared.events,
        );
        let mut out = autopilot.step(&settings.autopilot, &input, now);
        servo_pwm::write_all(&out.pulses);
        out.status.loop_us = (clock::now() - now).as_us() as u32;
        out.status.missed = missed;
        io::publish(
            &out,
            now,
            log_timer.ready(now),
            &mut cx.shared.vehicle,
            &mut cx.shared.logs,
        );

        // next cycle; if we're late, skip ahead instead of running a burst
        next += period;
        if clock::now() > next {
            missed += 1;
            next = clock::now();
        }
        sleep_until(next).await;
    }
}
