//! Time base: GPT2 counting microseconds (BSP PERCLK / divider), extended to 64 bits.
//! [`now()`] is the autopilot's `Instant` (µs since boot, never wraps).
//! The BSP already divides the 24 MHz crystal down to 1 MHz for PERCLK;
//! dividing by 24 again makes every reported duration 24 times too short.

use autopilot::core::Instant;
use core::cell::RefCell;
use cortex_m::interrupt::Mutex;
use teensy4_bsp::hal::gpt::{ClockSource, Gpt, Mode};
use teensy4_bsp::board::PERCLK_FREQUENCY;

struct Clock {
    gpt: Gpt,
    high: u32,
    last: u32,
}

static CLOCK: Mutex<RefCell<Option<Clock>>> = Mutex::new(RefCell::new(None));

pub fn start(mut gpt: Gpt) {
    gpt.disable();
    gpt.set_clock_source(ClockSource::PeripheralClock);
    const _: () = assert!(PERCLK_FREQUENCY % 1_000_000 == 0);
    gpt.set_divider(PERCLK_FREQUENCY / 1_000_000);
    gpt.set_mode(Mode::FreeRunning);
    gpt.set_reset_on_enable(true);
    gpt.enable();
    cortex_m::interrupt::free(|cs| {
        *CLOCK.borrow(cs).borrow_mut() = Some(Clock {
            gpt,
            high: 0,
            last: 0,
        })
    });
}

/// Microseconds since start. Must be called at least once per 71 minutes
/// (every task does, many times per second) to catch counter wraps.
pub fn now_us() -> u64 {
    cortex_m::interrupt::free(|cs| {
        let mut c = CLOCK.borrow(cs).borrow_mut();
        let Some(c) = c.as_mut() else { return 0 };
        let count = c.gpt.count();
        if count < c.last {
            c.high = c.high.wrapping_add(1);
        }
        c.last = count;
        (c.high as u64) << 32 | count as u64
    })
}

/// The current time as the autopilot's `Instant`.
pub fn now() -> Instant {
    Instant::from_us(now_us())
}

/// Busy-wait (only for short hardware delays, e.g. SD card init).
pub fn delay_us(us: u32) {
    let end = now_us() + us as u64;
    while now_us() < end {}
}

#[cfg(feature = "selftest")]
pub mod tests;
