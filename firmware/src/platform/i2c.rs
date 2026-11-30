//! Sensor I2C bus, with the clock/pad timings used by Teensy Arduino Wire.
//! C++ streamed IMU/range on this wiring; BSP's unfiltered 8 MHz ideal timing
//! did not. This 24 MHz parity candidate still requires on-board verification.
//! Pin-low timeout is ~15 ms; controller recovery preserves configuration.

use embedded_hal::i2c::{ErrorType, I2c, Operation};
use teensy4_bsp::hal::lpi2c::{ControllerStatus, Lpi2c};

const LPI2C1_BASE: usize = 0x403F_0000;
const MCR: usize = 0x10;
const MCFGR3: usize = 0x2C;
const MCR_MEN: u32 = 1 << 0;
/// PINLOW counts 256 prescaled clock cycles.
const STRETCH_TIMEOUT_US: u32 = 15_000;

/// WireIMXRT.cpp (Teensy platform 5.2.0), 24 MHz oscillator root.
/// Keep FIFO watermarks at the HAL defaults: its polling algorithm differs
/// from Wire and must receive a single byte without waiting for a second.
pub fn timings(khz: u32) -> teensy4_bsp::hal::lpi2c::Timing {
    use teensy4_bsp::hal::lpi2c::{ClockConfiguration, Prescaler, Timing};
    let (clkhi, clklo, sethold, datavd, filter, prescale, busidle) = if khz >= 400 {
        (26, 28, 18, 12, 2, Prescaler::Prescaler1, 3600)
    } else {
        (55, 59, 40, 25, 5, Prescaler::Prescaler2, 3000)
    };
    Timing::new(ClockConfiguration {
        clkhi, clklo, sethold, datavd, filtsda: filter, filtscl: filter,
    }, prescale).override_busidle(busidle)
}


pub struct SensorBus {
    inner: Lpi2c,
    pub errors: u32,
}

impl SensorBus {
    pub fn new(mut inner: Lpi2c, khz: u32) -> Self {
        let cycles_per_us = if khz >= 400 { 24 } else { 12 };
        let pinlow = (STRETCH_TIMEOUT_US * cycles_per_us / 256 + 1) << 8;
        // SAFETY: we own LPI2C1 (moved in). MCFGR3 may only change while the controller is disabled.
        unsafe {
            let mcr = (LPI2C1_BASE + MCR) as *mut u32;
            let cfgr3 = (LPI2C1_BASE + MCFGR3) as *mut u32;
            let was = core::ptr::read_volatile(mcr);
            core::ptr::write_volatile(mcr, was & !MCR_MEN);
            core::ptr::write_volatile(cfgr3, pinlow);
            // Match Wire's secondary clock timing too (not used in standard mode).
            let primary = core::ptr::read_volatile((LPI2C1_BASE + 0x48) as *const u32);
            core::ptr::write_volatile((LPI2C1_BASE + 0x50) as *mut u32, primary);
            core::ptr::write_volatile(mcr, was);
        }
        inner.clear_fifo();
        Self { inner, errors: 0 }
    }

    fn recover(&mut self) {
        self.errors = self.errors.wrapping_add(1);
        self.inner.set_controller_enable(false);
        // Disabling + flushing alone leaves the previous transfer's state
        // behind. On hardware an address-only scan then reported alternating
        // phantom ACKs after NACKs. Reset the controller and restore its timing.
        const CONFIG: [usize; 7] = [0x20, 0x24, 0x28, 0x2C, 0x48, 0x50, 0x58];
        // SAFETY: this instance exclusively owns LPI2C1; controller is disabled.
        let saved = CONFIG.map(|offset| unsafe {
            core::ptr::read_volatile((LPI2C1_BASE + offset) as *const u32)
        });
        self.inner.reset_controller();
        for (offset, value) in CONFIG.into_iter().zip(saved) {
            unsafe { core::ptr::write_volatile((LPI2C1_BASE + offset) as *mut u32, value) };
        }
        self.inner.set_controller_enable(true);
    }
}

impl ErrorType for SensorBus {
    type Error = ControllerStatus;
}

impl I2c for SensorBus {
    fn transaction(
        &mut self,
        address: u8,
        operations: &mut [Operation<'_>],
    ) -> Result<(), Self::Error> {
        // Recovery can release the controller before the bus-idle detector has
        // observed STOP. Back-to-back scan probes must allow that to settle.
        let start = super::clock::now_us();
        while self.inner.controller_status().contains(ControllerStatus::BUS_BUSY) {
            if super::clock::now_us() - start >= 1000 {
                let status = self.inner.controller_status();
                self.recover();
                return Err(status);
            }
        }
        let result = self.inner.transaction(address, operations);
        if result.is_err() {
            self.recover();
        }
        result
    }
}

#[cfg(feature = "selftest")]
pub mod tests;
