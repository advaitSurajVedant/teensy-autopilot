//! The sensor I2C bus (LPI2C1, pins 18/19) with two safety additions:
//! * a pin-low timeout, so a sensor holding SCL/SDA low makes the transfer fail
//!   (~40 ms) instead of hanging the task forever;
//! * recovery after an error (FIFO flush, controller reset), so one bad
//!   transfer doesn't poison the next one.

use embedded_hal::i2c::{ErrorType, I2c, Operation};
use teensy4_bsp::hal::lpi2c::{ControllerStatus, Lpi2c};

const LPI2C1_BASE: usize = 0x403F_0000;
const MCR: usize = 0x10;
const MCFGR3: usize = 0x2C;
const MCR_MEN: u32 = 1 << 0;
/// PINLOW is 12 bits, in units of 256 functional-clock cycles: 4095 * 256 / 24 MHz ~= 44 ms.
const PINLOW_MAX: u32 = 0xFFF << 8;

pub struct SensorBus {
    inner: Lpi2c,
    pub errors: u32,
}

impl SensorBus {
    pub fn new(mut inner: Lpi2c) -> Self {
        // SAFETY: we own LPI2C1 (moved in). MCFGR3 may only change while the controller is disabled.
        unsafe {
            let mcr = (LPI2C1_BASE + MCR) as *mut u32;
            let cfgr3 = (LPI2C1_BASE + MCFGR3) as *mut u32;
            let was = core::ptr::read_volatile(mcr);
            core::ptr::write_volatile(mcr, was & !MCR_MEN);
            core::ptr::write_volatile(cfgr3, PINLOW_MAX);
            core::ptr::write_volatile(mcr, was);
        }
        inner.clear_fifo();
        Self { inner, errors: 0 }
    }

    fn recover(&mut self) {
        self.errors = self.errors.wrapping_add(1);
        self.inner.set_controller_enable(false);
        self.inner.clear_fifo();
        self.inner.clear_controller_status(ControllerStatus::all());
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
        let result = self.inner.transaction(address, operations);
        if result.is_err() {
            self.recover();
        }
        result
    }
}
