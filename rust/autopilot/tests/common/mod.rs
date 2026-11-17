//! Fake hardware for host tests.
#![allow(dead_code)]

use std::collections::VecDeque;

use autopilot::core::LogOutput;
use autopilot::drivers::ByteStream;
use embedded_hal::i2c::{ErrorKind, ErrorType, I2c, Operation};

/// I2C bus whose behaviour is a closure: (address, bytes written, read buffer) -> ok?
/// A write followed by a read in one transaction arrives as one call.
pub struct FakeI2c<F: FnMut(u8, &[u8], &mut [u8]) -> bool> {
    pub handler: F,
    pub transactions: u32,
}

impl<F: FnMut(u8, &[u8], &mut [u8]) -> bool> FakeI2c<F> {
    pub fn new(handler: F) -> Self {
        Self {
            handler,
            transactions: 0,
        }
    }
}

#[derive(Debug)]
pub struct Nack;
impl embedded_hal::i2c::Error for Nack {
    fn kind(&self) -> ErrorKind {
        ErrorKind::Other
    }
}

impl<F: FnMut(u8, &[u8], &mut [u8]) -> bool> ErrorType for FakeI2c<F> {
    type Error = Nack;
}

impl<F: FnMut(u8, &[u8], &mut [u8]) -> bool> I2c for FakeI2c<F> {
    fn transaction(&mut self, address: u8, ops: &mut [Operation<'_>]) -> Result<(), Nack> {
        self.transactions += 1;
        let mut written: Vec<u8> = Vec::new();
        let mut ok = true;
        let mut any_read = false;
        for op in ops.iter_mut() {
            match op {
                Operation::Write(w) => written.extend_from_slice(w),
                Operation::Read(r) => {
                    any_read = true;
                    ok &= (self.handler)(address, &written, r);
                }
            }
        }
        if !any_read {
            ok &= (self.handler)(address, &written, &mut []);
        }
        if ok {
            Ok(())
        } else {
            Err(Nack)
        }
    }
}

#[derive(Default)]
pub struct FakeUart {
    pub rx: VecDeque<u8>,
    pub tx: Vec<u8>,
    pub baud: u32,
    pub space: usize,
}

impl FakeUart {
    pub fn new() -> Self {
        Self {
            space: 4096,
            ..Default::default()
        }
    }
    pub fn feed(&mut self, bytes: &[u8]) {
        self.rx.extend(bytes);
    }
}

impl ByteStream for FakeUart {
    fn set_baud(&mut self, baud: u32) {
        self.baud = baud;
    }
    fn read_byte(&mut self) -> Option<u8> {
        self.rx.pop_front()
    }
    fn write(&mut self, data: &[u8]) -> usize {
        self.tx.extend_from_slice(data);
        data.len()
    }
    fn write_space(&self) -> usize {
        self.space
    }
}

#[derive(Default)]
pub struct CaptureLog(pub String);
impl LogOutput for CaptureLog {
    fn write_str(&mut self, text: &str) {
        self.0.push_str(text);
    }
}
impl CaptureLog {
    pub fn contains(&self, s: &str) -> bool {
        self.0.contains(s)
    }
}

pub fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}
