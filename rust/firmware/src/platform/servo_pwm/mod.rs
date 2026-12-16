//! 12 servo/ESC outputs driven from PIT channel 0. The pure edge timing lives in
//! `autopilot::drivers::servo::FrameScheduler` (unit tested on the PC); this file
//! only flips pins and reloads the timer. The driver lives in a global slot:
//! bind the PIT interrupt (highest priority) to `servo_pwm::on_interrupt()`;
//! tasks call `servo_pwm::write_all()` / `servo_pwm::with()`.

use core::cell::RefCell;

use autopilot::drivers::servo::{FrameScheduler, CHANNELS};
use cortex_m::interrupt::Mutex;
use teensy4_bsp::board::PERCLK_FREQUENCY;
use teensy4_bsp::hal::gpio::Output;
use teensy4_bsp::hal::pit::{Channel, Pit};

const TICKS_PER_US: u32 = PERCLK_FREQUENCY / 1_000_000;
const CH: Channel = Channel::Chan0;

pub struct ServoPwm {
    pins: [Output; CHANNELS],
    pit: Pit,
    pub frames: FrameScheduler,
    next_edge_us: u64,
}

impl ServoPwm {
    pub fn new(pins: [Output; CHANNELS], mut pit: Pit, rate_hz: u32) -> Self {
        for p in &pins {
            p.clear();
        }
        pit.disable(CH);
        pit.clear_elapsed(CH);
        pit.set_interrupt_enable(CH, true);
        let mut s = Self {
            pins,
            pit,
            frames: FrameScheduler::new(rate_hz),
            next_edge_us: super::clock::now_us(),
        };
        s.schedule(1000);
        s
    }

    fn schedule(&mut self, us: u32) {
        // Keep absolute edge deadlines. Restarting a full relative delay after
        // the GPIO and PIT register accesses added ~17 us to every interval
        // on hardware (PERCLK runs at 1 MHz).
        self.next_edge_us += us as u64;
        self.pit.disable(CH);
        let now = super::clock::now_us();
        if self.next_edge_us <= now {
            self.next_edge_us = now + 2;
        }
        let remaining = (self.next_edge_us - now) as u32;
        self.pit
            // HAL accepts a tick count and already subtracts one for LDVAL.
            .set_load_timer_value(CH, remaining.max(2) * TICKS_PER_US);
        self.pit.enable(CH);
    }

    /// Call from the PIT interrupt.
    pub fn on_interrupt(&mut self) {
        if !self.pit.is_elapsed(CH) {
            return;
        }
        self.pit.clear_elapsed(CH);
        let edge = self.frames.next();
        for (i, pin) in self.pins.iter().enumerate() {
            if edge.clear & (1 << i) != 0 {
                pin.clear();
            }
        }
        for (i, pin) in self.pins.iter().enumerate() {
            if edge.set & (1 << i) != 0 {
                pin.set();
            }
        }
        self.schedule(edge.next_in_us);
    }

    /// Writes a full set of pulses (0 = off for that channel).
    pub fn write_all(&mut self, pulses: &[u16; CHANNELS]) {
        for (ch, &p) in pulses.iter().enumerate() {
            if p == 0 {
                self.frames.off(ch);
            } else {
                self.frames.set(ch, p);
            }
        }
    }
}

static PWM: Mutex<RefCell<Option<ServoPwm>>> = Mutex::new(RefCell::new(None));

pub fn install(pwm: ServoPwm) {
    cortex_m::interrupt::free(|cs| *PWM.borrow(cs).borrow_mut() = Some(pwm));
}

/// Call from the PIT interrupt.
pub fn on_interrupt() {
    cortex_m::interrupt::free(|cs| {
        if let Some(p) = PWM.borrow(cs).borrow_mut().as_mut() {
            p.on_interrupt();
        }
    });
}

/// Runs `f` on the installed outputs (e.g. to change one channel or the rate).
pub fn with<R>(f: impl FnOnce(&mut FrameScheduler) -> R) -> Option<R> {
    cortex_m::interrupt::free(|cs| {
        PWM.borrow(cs)
            .borrow_mut()
            .as_mut()
            .map(|p| f(&mut p.frames))
    })
}

/// Sets all 12 pulses at once (0 = off).
pub fn write_all(pulses: &[u16; CHANNELS]) {
    cortex_m::interrupt::free(|cs| {
        if let Some(p) = PWM.borrow(cs).borrow_mut().as_mut() {
            p.write_all(pulses);
        }
    });
}

/// Drives every servo pin low through raw GPIO registers (for the panic handler).
pub fn emergency_all_low() {
    const DR_CLEAR: usize = 0x88;
    const BASES: [usize; 4] = [0x401B_8000, 0x401B_C000, 0x401C_0000, 0x401C_4000];
    for (base, mask) in BASES.iter().zip(crate::board::SERVO_GPIO_MASKS) {
        // SAFETY: write-1-to-clear register; only clears our own output bits.
        unsafe { core::ptr::write_volatile((base + DR_CLEAR) as *mut u32, mask) };
    }
}

/// Actual pad level (requires SION; board setup enables it for test channel 1).
pub fn output_is_high(channel: usize) -> bool {
    cortex_m::interrupt::free(|cs| {
        PWM.borrow(cs)
            .borrow()
            .as_ref()
            .and_then(|p| p.pins.get(channel).map(|pin| pin.is_pad_high()))
            .unwrap_or(false)
    })
}

#[cfg(feature = "selftest")]
pub mod tests;
