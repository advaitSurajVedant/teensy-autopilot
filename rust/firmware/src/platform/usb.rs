//! USB serial (CDC-ACM) for the console and logs.
//!
//! * Enumerates with PJRC's Teensy serial VID/PID, so tools/bench.py and
//!   PlatformIO find the board like any Teensy.
//! * Opening the port at 134 baud reboots into the bootloader (Teensy
//!   convention), so uploads work without pressing the button.
//! * Output is buffered; when the buffer is full whole lines are dropped and
//!   counted, never blocking the caller.
//!
//! The stack lives in a global slot: bind USB_OTG1 to `usb::on_interrupt()` and
//! also call it periodically from a task; read console bytes with `usb::read()`,
//! log through the [`UsbLog`] handle.

use core::cell::RefCell;

use autopilot::core::LogOutput;
use cortex_m::interrupt::Mutex;
use heapless::Deque;
use teensy4_bsp as bsp;
use usb_device::bus::UsbBusAllocator;
use usb_device::device::{StringDescriptors, UsbDevice, UsbDeviceBuilder, UsbDeviceState, UsbVidPid};
use usbd_serial::SerialPort;

use bsp::usbd::{BusAdapter, EndpointMemory, EndpointState, Speed};

use super::reboot;

const VID_PID: UsbVidPid = UsbVidPid(0x16C0, 0x0483);
pub const TX_SIZE: usize = 16 * 1024;

static EP_MEMORY: EndpointMemory<2048> = EndpointMemory::new();
static EP_STATE: EndpointState = EndpointState::max_endpoints();

pub struct UsbSerial {
    device: UsbDevice<'static, BusAdapter>,
    serial: SerialPort<'static, BusAdapter>,
    tx: Deque<u8, TX_SIZE>,
    rx: Deque<u8, 512>,
    configured: bool,
    pub dropped_lines: u32,
}

// Only used from one RTIC context at a time (behind a lock).
unsafe impl Send for UsbSerial {}

impl UsbSerial {
    pub fn new(usb: bsp::usbd::Instances<1>) -> Self {
        let bus: &'static UsbBusAllocator<BusAdapter> = cortex_m::singleton!(
            : UsbBusAllocator<BusAdapter> = {
                let adapter = BusAdapter::with_speed(usb, &EP_MEMORY, &EP_STATE, Speed::LowFull);
                adapter.set_interrupts(true);
                UsbBusAllocator::new(adapter)
            }
        )
        .expect("USB initialized twice");
        let serial = SerialPort::new(bus);
        let device = UsbDeviceBuilder::new(bus, VID_PID)
            .strings(&[StringDescriptors::default()
                .manufacturer("Raven")
                .product("Raven autopilot V0")
                .serial_number("raven-v0")])
            .expect("USB strings")
            .device_class(usbd_serial::USB_CLASS_CDC)
            .max_packet_size_0(64)
            .expect("USB packet size")
            .build();
        Self {
            device,
            serial,
            tx: Deque::new(),
            rx: Deque::new(),
            configured: false,
            dropped_lines: 0,
        }
    }

    /// Services the USB stack, queues received bytes and sends queued output.
    pub fn poll(&mut self) {
        self.device.poll(&mut [&mut self.serial]);
        // imxrt-usbd requires this explicit transition to enable/prime bulk
        // endpoints. Enumeration and control requests work without it, but
        // serial reads/writes time out. Repeat after a USB reset/reconfiguration.
        if self.device.state() == UsbDeviceState::Configured {
            if !self.configured {
                self.device.bus().configure();
                self.configured = true;
            }
            let mut buf = [0u8; 64];
            if let Ok(n) = self.serial.read(&mut buf) {
                for &b in &buf[..n] {
                    let _ = self.rx.push_back(b);
                }
            }
        } else {
            self.configured = false;
        }
        if self.serial.line_coding().data_rate() == reboot::REBOOT_BAUD {
            reboot::into_bootloader();
        }
        self.flush();
    }

    /// True while a program on the PC has the port open.
    pub fn connected(&self) -> bool {
        self.serial.dtr()
    }

    fn flush(&mut self) {
        if !self.serial.dtr() {
            self.tx.clear(); // nobody listening: don't let old data pile up
            return;
        }
        while !self.tx.is_empty() {
            let (a, _) = self.tx.as_slices();
            let chunk = &a[..a.len().min(64)];
            match self.serial.write(chunk) {
                Ok(n) if n > 0 => {
                    for _ in 0..n {
                        self.tx.pop_front();
                    }
                }
                _ => break,
            }
        }
    }
}

static USB: Mutex<RefCell<Option<UsbSerial>>> = Mutex::new(RefCell::new(None));

pub fn install(usb: UsbSerial) {
    cortex_m::interrupt::free(|cs| *USB.borrow(cs).borrow_mut() = Some(usb));
}

/// Call from the USB interrupt and every millisecond or so from a task.
pub fn on_interrupt() {
    cortex_m::interrupt::free(|cs| {
        if let Some(u) = USB.borrow(cs).borrow_mut().as_mut() {
            u.poll();
        }
    });
}

/// Next received console byte.
pub fn read() -> Option<u8> {
    cortex_m::interrupt::free(|cs| {
        USB.borrow(cs)
            .borrow_mut()
            .as_mut()
            .and_then(|u| u.rx.pop_front())
    })
}

/// Lines dropped because the PC wasn't reading fast enough.
pub fn dropped_lines() -> u32 {
    cortex_m::interrupt::free(|cs| {
        USB.borrow(cs)
            .borrow()
            .as_ref()
            .map_or(0, |u| u.dropped_lines)
    })
}

/// Free space in the output buffer, in bytes.
pub fn tx_free() -> usize {
    cortex_m::interrupt::free(|cs| {
        USB.borrow(cs)
            .borrow()
            .as_ref()
            .map_or(0, |u| TX_SIZE - u.tx.len())
    })
}

/// Log output that writes to the USB serial port.
pub struct UsbLog;
impl LogOutput for UsbLog {
    fn write_str(&mut self, text: &str) {
        cortex_m::interrupt::free(|cs| {
            if let Some(u) = USB.borrow(cs).borrow_mut().as_mut() {
                u.write_str(text);
            }
        });
    }
}

impl LogOutput for UsbSerial {
    fn write_str(&mut self, text: &str) {
        if self.tx.capacity() - self.tx.len() < text.len() {
            self.dropped_lines = self.dropped_lines.wrapping_add(1);
            return;
        }
        for b in text.bytes() {
            let _ = self.tx.push_back(b);
        }
        self.flush();
    }
}
