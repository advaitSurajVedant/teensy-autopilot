//! Board tests for the time base (GPT2 at 1 MHz), checked against the CPU's own
//! cycle counter (DWT, 600 MHz). Teensy: `python tools/test.py clock --board`.
use super::*;
use autopilot::testkit::prelude::*;
use cortex_m::peripheral::DWT;

autopilot::cases!("platform/clock": on_board:
    counts_microseconds,
    never_goes_backwards,
    delay_us_waits_long_enough,
);

/// CPU cycles per microsecond (600 MHz core).
const CYCLES_PER_US: u64 = teensy4_bsp::board::ARM_FREQUENCY as u64 / 1_000_000;

/// Elapsed µs by the cycle counter while `f` runs (good for up to ~7 s).
fn cycles_us(f: impl FnOnce()) -> u64 {
    let start = DWT::cycle_count();
    f();
    DWT::cycle_count().wrapping_sub(start) as u64 / CYCLES_PER_US
}

fn counts_microseconds(_: &mut Board) -> TestResult {
    ensure!(DWT::cycle_counter_enabled(), "the selftest firmware enables the cycle counter at boot");
    let mut gpt_us = 0;
    let cpu_us = cycles_us(|| {
        let start = now_us();
        while now_us() - start < 10_000 {}
        gpt_us = now_us() - start;
    });
    // Both clocks come from the same crystal: they agree to well under 1 %.
    ensure_near!(cpu_us, gpt_us, gpt_us / 100);
    Ok(())
}

fn never_goes_backwards(_: &mut Board) -> TestResult {
    let mut last = now_us();
    for _ in 0..100_000 {
        let t = now_us();
        ensure!(t >= last, "{t} after {last}");
        last = t;
    }
    Ok(())
}

fn delay_us_waits_long_enough(_: &mut Board) -> TestResult {
    for want in [10u32, 500, 2000] {
        let took = cycles_us(|| delay_us(want));
        ensure!(took >= want as u64 && took <= want as u64 + 5, "delay_us({want}) took {took} us");
    }
    Ok(())
}
