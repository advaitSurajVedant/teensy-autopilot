//! Interrupt-driven UART with RX/TX ring buffers (implements the autopilot's
//! `ByteStream`). The LPUART's hardware buffer is tiny, so the interrupt moves
//! bytes into/out of software queues; tasks never wait on the wire.
//!
//! Each port lives in a global slot guarded by short critical sections, so the
//! interrupt handler and the owning task never need an RTIC lock:
//! bind the UART's interrupt to `uart::on_interrupt(Port::Gps)`, and give the
//! task a [`UartPort`] handle (it implements `ByteStream`).

use core::cell::RefCell;

use autopilot::drivers::{ByteStream, PortStats};
use cortex_m::interrupt::Mutex;
use heapless::Deque;
use teensy4_bsp::board::lpuart_baud;
use teensy4_bsp::hal::lpuart::{Direction, Interrupts, Lpuart, ReadFlags, Status};

pub const RX_SIZE: usize = 4096;
pub const TX_SIZE: usize = 4096;

/// LPUART CTRL register offset and its transmit-interrupt-enable bit (i.MX RT1060 RM, 49.4.1.7).
const CTRL_OFFSET: usize = 0x18;
const CTRL_TIE: u32 = 1 << 23;

pub struct Uart {
    port: Lpuart,
    ctrl: *mut u32,
    rx: Deque<u8, RX_SIZE>,
    tx: Deque<u8, TX_SIZE>,
    stats: PortStats,
}

// The raw CTRL pointer is only used while the owner holds the Uart (RTIC lock or interrupt).
unsafe impl Send for Uart {}

impl Uart {
    pub fn new(mut port: Lpuart) -> Self {
        let base = port.data() as usize - 0x1C; // DATA register is at offset 0x1C
        port.disable(|p| {
            p.disable_fifo(Direction::Tx);
            p.disable_fifo(Direction::Rx);
            p.set_interrupts(Interrupts::RECEIVE_FULL);
        });
        Self {
            port,
            ctrl: (base + CTRL_OFFSET) as *mut u32,
            rx: Deque::new(),
            tx: Deque::new(),
            stats: PortStats::default(),
        }
    }

    fn set_tx_interrupt(&mut self, enable: bool) {
        // SAFETY: read-modify-write of our own UART's CTRL register while we hold &mut self.
        unsafe {
            let v = core::ptr::read_volatile(self.ctrl);
            core::ptr::write_volatile(self.ctrl, if enable { v | CTRL_TIE } else { v & !CTRL_TIE });
        }
    }

    /// Call from the UART's interrupt handler.
    pub fn on_interrupt(&mut self) {
        // imxrt-hal 0.6.1 merges unmasked FIFO bits into Status: FIFO TXEMPT
        // (bit 23) shifts onto STAT OR (bit 19), falsely reporting an overrun
        // on almost every byte. Read the actual STAT register for this counter.
        // SAFETY: STAT immediately precedes our owned CTRL register.
        let stat = unsafe { core::ptr::read_volatile(self.ctrl.sub(1)) };
        if stat & (1 << 19) != 0 {
            self.stats.rx_overruns += 1;
        }
        self.port.clear_status(Status::W1C);
        while self.port.status().contains(Status::RECEIVE_FULL) {
            let data = self.port.read_data();
            let flags = data.flags();
            if flags.contains(ReadFlags::RXEMPT) {
                break;
            }
            if flags.intersects(ReadFlags::FRAME_ERROR | ReadFlags::PARITY_ERROR | ReadFlags::NOISY)
            {
                self.stats.rx_errors += 1;
                continue;
            }
            self.stats.rx_bytes = self.stats.rx_bytes.wrapping_add(1);
            if self.rx.push_back(u8::from(data)).is_err() {
                self.stats.rx_overruns += 1; // software queue full: the task is not keeping up
            }
        }
        while self.port.status().contains(Status::TRANSMIT_EMPTY) {
            match self.tx.pop_front() {
                Some(b) => self.port.write_byte(b),
                None => {
                    self.set_tx_interrupt(false);
                    break;
                }
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Port {
    /// Serial2 (LPUART4), pins 7/8: GPS
    Gps = 0,
    /// Serial1 (LPUART6), pins 0/1: ELRS radio
    Radio = 1,
}

static PORTS: [Mutex<RefCell<Option<Uart>>>; 2] = [
    Mutex::new(RefCell::new(None)),
    Mutex::new(RefCell::new(None)),
];

/// Puts a configured UART into its global slot and returns the task-side handle.
pub fn install(port: Port, uart: Uart) -> UartPort {
    cortex_m::interrupt::free(|cs| *PORTS[port as usize].borrow(cs).borrow_mut() = Some(uart));
    UartPort(port)
}

fn with<R>(port: Port, f: impl FnOnce(&mut Uart) -> R) -> Option<R> {
    cortex_m::interrupt::free(|cs| PORTS[port as usize].borrow(cs).borrow_mut().as_mut().map(f))
}

/// Call from the port's interrupt handler.
pub fn on_interrupt(port: Port) {
    with(port, |u| u.on_interrupt());
}

/// Task-side handle to a UART (implements `ByteStream`). It is the port's only
/// owner on the task side; the interrupt fills/drains its queues.
pub struct UartPort(Port);

impl UartPort {
    pub fn name(&self) -> &'static str {
        match self.0 {
            Port::Gps => "gps",
            Port::Radio => "radio",
        }
    }
}

impl ByteStream for UartPort {
    fn stats(&self) -> PortStats {
        with(self.0, |u| u.stats).unwrap_or_default()
    }
    fn set_baud(&mut self, baud: u32) {
        with(self.0, |u| u.set_baud(baud));
    }
    fn read_byte(&mut self) -> Option<u8> {
        with(self.0, |u| u.read_byte()).flatten()
    }
    fn write(&mut self, data: &[u8]) -> usize {
        with(self.0, |u| u.write(data)).unwrap_or(0)
    }
    fn write_space(&self) -> usize {
        with(self.0, |u| u.write_space()).unwrap_or(0)
    }
}

impl ByteStream for Uart {
    fn stats(&self) -> PortStats {
        self.stats
    }

    fn set_baud(&mut self, baud: u32) {
        self.port.disable(|p| p.set_baud(&lpuart_baud(baud)));
        self.rx.clear();
    }

    fn read_byte(&mut self) -> Option<u8> {
        self.rx.pop_front()
    }

    fn write(&mut self, data: &[u8]) -> usize {
        let mut n = 0;
        for &b in data {
            if self.tx.push_back(b).is_err() {
                self.stats.tx_dropped += (data.len() - n) as u32;
                break;
            }
            n += 1;
        }
        self.stats.tx_bytes = self.stats.tx_bytes.wrapping_add(n as u32);
        if n > 0 {
            self.set_tx_interrupt(true); // the interrupt drains the queue
        }
        n
    }

    fn write_space(&self) -> usize {
        self.tx.capacity() - self.tx.len()
    }
}
