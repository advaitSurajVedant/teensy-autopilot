//! Servo/ESC pulse generation logic (12 channels, one shared frame rate).
//!
//! The firmware drives the pins from a timer interrupt; this module computes
//! *when* each edge happens, so that logic is unit-tested on the PC:
//! at the start of each frame every active channel goes high, then channels go
//! low in order of pulse width, then the line rests until the next frame.

pub const CHANNELS: usize = 12;
pub const MIN_US: u16 = 500;
pub const MAX_US: u16 = 2500;

/// What the interrupt must do now, and how long until it runs again.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Edge {
    /// Channels (bit per channel) to drive high now.
    pub set: u16,
    /// Channels to drive low now.
    pub clear: u16,
    /// Microseconds until the next call.
    pub next_in_us: u32,
}

#[derive(Clone, Debug)]
pub struct FrameScheduler {
    /// Commanded pulse per channel; 0 = off (no pulses).
    pulses: [u16; CHANNELS],
    frame_us: u32,
    // Current frame (a snapshot, so changes mid-frame wait for the next frame)
    order: [u8; CHANNELS],
    widths: [u16; CHANNELS],
    count: usize,
    index: usize,
    elapsed_us: u32,
}

impl FrameScheduler {
    pub fn new(rate_hz: u32) -> Self {
        Self {
            pulses: [0; CHANNELS],
            frame_us: 1_000_000 / rate_hz.clamp(40, 400),
            order: [0; CHANNELS],
            widths: [0; CHANNELS],
            count: 0,
            index: 0,
            elapsed_us: 0,
        }
    }

    pub fn set_rate(&mut self, rate_hz: u32) {
        self.frame_us = 1_000_000 / rate_hz.clamp(40, 400);
    }

    /// Commands one channel. Returns false (and changes nothing) outside 500..2500 us.
    pub fn set(&mut self, channel: usize, pulse_us: u16) -> bool {
        if channel >= CHANNELS || !(MIN_US..=MAX_US).contains(&pulse_us) {
            return false;
        }
        // Keep the pulse shorter than the frame, leaving 100 us of low time.
        let limit = (self.frame_us.saturating_sub(100)).min(u16::MAX as u32) as u16;
        self.pulses[channel] = pulse_us.min(limit);
        true
    }

    pub fn off(&mut self, channel: usize) {
        if channel < CHANNELS {
            self.pulses[channel] = 0;
        }
    }

    pub fn all_off(&mut self) {
        self.pulses = [0; CHANNELS];
    }

    pub fn pulse(&self, channel: usize) -> u16 {
        self.pulses.get(channel).copied().unwrap_or(0)
    }

    pub fn pulses(&self) -> [u16; CHANNELS] {
        self.pulses
    }

    /// Called from the timer interrupt; returns what to do and when to call again.
    pub fn next(&mut self) -> Edge {
        if self.index >= self.count {
            return self.start_frame();
        }
        // Clear every channel whose pulse ends now (equal widths end together).
        let now = self.widths[self.index] as u32;
        let mut clear = 0u16;
        while self.index < self.count && self.widths[self.index] as u32 <= now {
            clear |= 1 << self.order[self.index];
            self.index += 1;
        }
        let next_at = if self.index < self.count {
            self.widths[self.index] as u32
        } else {
            self.frame_us
        };
        self.elapsed_us = next_at;
        Edge {
            set: 0,
            clear,
            next_in_us: next_at - now,
        }
    }

    fn start_frame(&mut self) -> Edge {
        self.count = 0;
        for (ch, &p) in self.pulses.iter().enumerate() {
            if p != 0 {
                self.order[self.count] = ch as u8;
                self.widths[self.count] = p;
                self.count += 1;
            }
        }
        // Sort channels by pulse width (insertion sort: 12 items).
        for i in 1..self.count {
            let mut j = i;
            while j > 0 && self.widths[j - 1] > self.widths[j] {
                self.widths.swap(j - 1, j);
                self.order.swap(j - 1, j);
                j -= 1;
            }
        }
        self.index = 0;
        self.elapsed_us = 0;
        let set = self.order[..self.count]
            .iter()
            .fold(0u16, |m, &c| m | 1 << c);
        let next_in_us = if self.count > 0 {
            self.widths[0] as u32
        } else {
            self.frame_us
        };
        Edge {
            set,
            clear: 0,
            next_in_us,
        }
    }
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
