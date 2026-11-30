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
    reported_baro_errors: u8,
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
        Self { inner, errors: 0, reported_baro_errors: 0 }
    }

    /// The controller reset cannot release a slave interrupted mid-byte by an
    /// upload. Wire has force_clock(); provide the equivalent bounded bus clear.
    fn clear_physical_bus(&mut self) {
        use autopilot::drivers::i2c::{clear_bus, RecoveryLines};
        const SCL: u32 = 1 << 16; // pin 19, GPIO_AD_B1_00
        const SDA: u32 = 1 << 17; // pin 18, GPIO_AD_B1_01
        const MASK: u32 = SCL | SDA;
        const MUX_SCL: usize = 0x401F_80FC;
        const MUX_SDA: usize = 0x401F_8100;
        fn read(addr: usize) -> u32 { unsafe { core::ptr::read_volatile(addr as *const u32) } }
        fn write(addr: usize, value: u32) { unsafe { core::ptr::write_volatile(addr as *mut u32, value) } }
        // BSP routes these pads to GPIO1, not Arduino's fast GPIO6.
        const GPIO: usize = 0x401B_8000;
        struct Lines;
        impl RecoveryLines for Lines {
            fn scl(&mut self, high: bool) { write(GPIO + if high { 0x84 } else { 0x88 }, SCL); }
            fn sda(&mut self, high: bool) { write(GPIO + if high { 0x84 } else { 0x88 }, SDA); }
            fn levels(&self) -> (bool, bool) {
                let psr = read(GPIO + 8);
                (psr & SCL != 0, psr & SDA != 0)
            }
            fn delay(&mut self) { super::clock::delay_us(5); }
        }
        // Exclusively own pins 18/19 via LPI2C. Their ODE pad bit stays set:
        // writing HIGH releases the line, never drives against a sensor.
        let mux = (read(MUX_SCL), read(MUX_SDA));
        let direction = read(GPIO + 4) & MASK;
        write(GPIO + 0x84, MASK);
        write(GPIO + 4, read(GPIO + 4) | MASK);
        write(MUX_SCL, 5 | 0x10);
        write(MUX_SDA, 5 | 0x10);
        clear_bus(&mut Lines);
        write(MUX_SCL, mux.0);
        write(MUX_SDA, mux.1);
        write(GPIO + 4, (read(GPIO + 4) & !MASK) | direction);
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
        self.clear_physical_bus();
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
        if let Err(status) = result {
            if address == 0x77 && self.reported_baro_errors < 8 {
                use autopilot::core::{LogLine, LogOutput};
                let mut line = LogLine::start("#i2c_baro_error", super::clock::now());
                let command = operations.first().and_then(|op| match op {
                    Operation::Write(bytes) => bytes.first().copied(),
                    Operation::Read(_) => None,
                }).unwrap_or(255);
                line.u(status.bits()).u(command as u32);
                super::usb::UsbLog.line(&mut line);
                self.reported_baro_errors += 1;
            }
            self.recover();
        }
        result
    }
}

#[cfg(feature = "selftest")]
pub mod tests;
