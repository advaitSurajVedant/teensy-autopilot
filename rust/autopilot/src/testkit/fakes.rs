//! Stand-ins for hardware, so drivers and services can be tested without a board.
//! They only use `core` + `heapless`, so the same tests also run on the Teensy.

use embedded_hal::i2c::{ErrorKind, ErrorType, I2c, Operation};

use crate::core::{Instant, LogOutput};
use crate::drivers::ByteStream;

/// Shorthand for a time in milliseconds since boot.
pub fn ms(v: u64) -> Instant {
    Instant::from_ms(v)
}

/// An I2C bus whose devices are a closure: `(address, bytes written, read buffer) -> ack?`.
/// A write followed by a read in one transaction arrives as one call; a write on its
/// own arrives with an empty read buffer.
///
/// ```ignore
/// let mut bus = FakeI2c::new(|addr, written, read| {
///     if addr != 0x77 { return false; }       // nobody home: NACK
///     read.fill(0xAB);                        // what the chip answers
///     true
/// });
/// ```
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

/// The error a [`FakeI2c`] returns when its closure says "no ack".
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
        let mut written: heapless::Vec<u8, 64> = heapless::Vec::new();
        let mut ok = true;
        let mut any_read = false;
        for op in ops.iter_mut() {
            match op {
                Operation::Write(w) => {
                    let _ = written.extend_from_slice(w);
                }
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

/// A serial port: feed it bytes to receive, and look at what the driver sent.
pub struct FakeUart {
    pub rx: heapless::Deque<u8, 2048>,
    pub tx: heapless::Vec<u8, 4096>,
    pub baud: u32,
    /// How many bytes `write` accepts before the port is "full".
    pub space: usize,
}

impl Default for FakeUart {
    fn default() -> Self {
        Self::new()
    }
}

impl FakeUart {
    pub fn new() -> Self {
        Self {
            rx: heapless::Deque::new(),
            tx: heapless::Vec::new(),
            baud: 0,
            space: 4096,
        }
    }

    /// Queues bytes for the driver to read.
    pub fn feed(&mut self, bytes: &[u8]) {
        for &b in bytes {
            let _ = self.rx.push_back(b);
        }
    }

    /// True if the driver sent `needle` somewhere in its output.
    pub fn sent(&self, needle: &[u8]) -> bool {
        contains(&self.tx, needle)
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
        let n = data.len().min(self.tx.capacity() - self.tx.len());
        let _ = self.tx.extend_from_slice(&data[..n]);
        n
    }
    fn write_space(&self) -> usize {
        self.space
    }
}

/// Collects log lines so a test can check what was printed.
#[derive(Default)]
pub struct CaptureLog(pub heapless::String<4096>);

impl LogOutput for CaptureLog {
    fn write_str(&mut self, text: &str) {
        let _ = self.0.push_str(text);
    }
}

impl CaptureLog {
    pub fn contains(&self, s: &str) -> bool {
        self.0.contains(s)
    }
}

/// True if `needle` appears in `haystack`.
pub fn contains(haystack: &[u8], needle: &[u8]) -> bool {
    needle.is_empty() || haystack.windows(needle.len()).any(|w| w == needle)
}

/// Bytes from a hex string like `"fd09..."` (golden frames).
pub fn hex<const N: usize>(s: &str) -> heapless::Vec<u8, N> {
    let mut out = heapless::Vec::new();
    let b = s.as_bytes();
    let digit = |c: u8| match c {
        b'0'..=b'9' => c - b'0',
        b'a'..=b'f' => c - b'a' + 10,
        b'A'..=b'F' => c - b'A' + 10,
        _ => 0,
    };
    for pair in b.chunks(2) {
        if pair.len() == 2 {
            let _ = out.push(digit(pair[0]) << 4 | digit(pair[1]));
        }
    }
    out
}

/// An output pin (reset, enable) whose level a test can read back through the `Cell`
/// it was made from: `let level = Cell::new(false); let pin = FakePin(&level);`
pub struct FakePin<'a>(pub &'a core::cell::Cell<bool>);

impl embedded_hal::digital::ErrorType for FakePin<'_> {
    type Error = core::convert::Infallible;
}

impl embedded_hal::digital::OutputPin for FakePin<'_> {
    fn set_low(&mut self) -> Result<(), Self::Error> {
        self.0.set(false);
        Ok(())
    }
    fn set_high(&mut self) -> Result<(), Self::Error> {
        self.0.set(true);
        Ok(())
    }
}
