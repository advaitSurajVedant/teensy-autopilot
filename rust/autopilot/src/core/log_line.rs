//! One CSV log line: `<stream>,<t_us>,<field>,...\n` (time in µs since boot).
//! `tools/bench.py` reads it (and the C++ branch's `t_ms` lines).

use core::fmt::Write;

use super::time::Instant;

pub const LOG_LINE_CAPACITY: usize = 256;

#[derive(Default)]
pub struct LogLine {
    buf: heapless::String<LOG_LINE_CAPACITY>,
    overflow: bool,
}

impl LogLine {
    pub fn new() -> Self {
        Self::default()
    }

    /// Starts a data line: `stream,t_us`.
    pub fn start(stream: &str, t: Instant) -> Self {
        let mut l = Self::new();
        l.raw(stream).u64(t.as_us());
        l
    }

    pub fn clear(&mut self) {
        self.buf.clear();
        self.overflow = false;
    }

    pub fn raw(&mut self, text: &str) -> &mut Self {
        if self.buf.push_str(text).is_err() {
            self.overflow = true;
        }
        self
    }

    pub fn fmt(&mut self, args: core::fmt::Arguments) -> &mut Self {
        if self.buf.write_fmt(args).is_err() {
            self.overflow = true;
        }
        self
    }

    pub fn u(&mut self, v: u32) -> &mut Self {
        self.fmt(format_args!(",{}", v))
    }
    pub fn u64(&mut self, v: u64) -> &mut Self {
        self.fmt(format_args!(",{}", v))
    }
    pub fn i(&mut self, v: i32) -> &mut Self {
        self.fmt(format_args!(",{}", v))
    }
    /// Float with a fixed number of decimals.
    pub fn f(&mut self, v: f32, decimals: usize) -> &mut Self {
        self.fmt(format_args!(",{:.*}", decimals, v))
    }
    pub fn d(&mut self, v: f64, decimals: usize) -> &mut Self {
        self.fmt(format_args!(",{:.*}", decimals, v))
    }
    pub fn s(&mut self, text: &str) -> &mut Self {
        self.raw(",").raw(text)
    }
    pub fn b(&mut self, v: bool) -> &mut Self {
        self.u(v as u32)
    }

    /// The finished line, with its newline.
    pub fn finish(&mut self) -> &str {
        if !self.buf.ends_with('\n') && self.buf.push('\n').is_err() {
            self.buf.pop();
            let _ = self.buf.push('\n');
        }
        &self.buf
    }

    pub fn as_str(&self) -> &str {
        &self.buf
    }
    pub fn overflowed(&self) -> bool {
        self.overflow
    }
}

/// Where log lines go (USB in bench firmware, USB + SD queues in the flight firmware).
pub trait LogOutput {
    fn write_str(&mut self, text: &str);

    fn line(&mut self, line: &mut LogLine) {
        self.write_str(line.finish());
    }
}

/// Discards everything.
pub struct NullLog;
impl LogOutput for NullLog {
    fn write_str(&mut self, _: &str) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn format_matches_cpp() {
        let mut l = LogLine::start("baro", Instant::from_us(1234));
        l.f(101325.04, 1).u(7).s("ok");
        assert_eq!(l.finish(), "baro,1234,101325.0,7,ok\n");
    }
}
