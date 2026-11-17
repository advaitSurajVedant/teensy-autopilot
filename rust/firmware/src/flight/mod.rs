//! The flight firmware's parts. `bin/flight.rs` declares the tasks and the data
//! they share; everything else is here:
//!
//! | file | what |
//! |---|---|
//! | `tasks/*.rs` | one file per task: its loop (schedule, read, call, publish) |
//! | `io.rs` | the shared data types and copy-in/copy-out helpers |
//! | `settings.rs` | every parameter |
//! | `devices.rs` | device names, health table, restart requests |
//! | `logging.rs` | log routing to USB and SD, schema list |
//! | `commands.rs` | flight-only console commands |

pub mod commands;
pub mod devices;
pub mod io;
pub mod logging;
pub mod settings;
pub mod tasks;

use autopilot::core::{Duration, Instant};
use firmware::platform::clock;
use rtic_monotonics::systick::prelude::*;

// Task sleeps: SysTick at 10 kHz = 100 µs resolution.
systick_monotonic!(Mono, 10_000);

/// Sleeps until `t` on the µs clock (returns at once if it has passed).
pub async fn sleep_until(t: Instant) {
    let now = clock::now();
    if t > now {
        sleep(t - now).await;
    }
}

pub async fn sleep(d: Duration) {
    let us = d.as_us().min(u32::MAX as u64) as u32;
    Mono::delay(us.micros()).await;
}
