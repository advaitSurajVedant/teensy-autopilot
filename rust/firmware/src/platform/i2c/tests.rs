//! Read back the actual controller configuration in selftest (400 kHz).
//! This is a hardware prerequisite, not proof of sensor operation.
use super::*;
use autopilot::testkit::prelude::*;

autopilot::cases!("platform/i2c": on_board: wire_timing_is_active);

fn wire_timing_is_active(_: &mut Board) -> TestResult {
    // SAFETY: read-only peripheral registers, selftest runs on the owner task.
    let read = |offset| unsafe { core::ptr::read_volatile((LPI2C1_BASE + offset) as *const u32) };
    ensure_eq!(read(0x48), 28 | (26 << 8) | (18 << 16) | (12 << 24));
    ensure_eq!(read(0x50), read(0x48));
    ensure_eq!(read(0x24) & 7, 0); // divide by one
    ensure_eq!(read(0x28), 3600 | (2 << 16) | (2 << 24));
    ensure_eq!(read(0x2C), 1407 << 8); // 15 ms at 24 MHz
    ensure_eq!(read(MCR) & MCR_MEN, MCR_MEN);
    Ok(())
}
