//! ELRS receiver (RadioMaster XR1 Nano) in MAVLink mode on a UART.
//!
//! In: RC_CHANNELS_OVERRIDE -> [`RcSample`], RADIO_STATUS -> link quality, a
//! ground-station HEARTBEAT -> `gcs_seen`. Every decoded frame is also returned
//! from [`Radio::poll`] so the telemetry service can answer PARAM_* / COMMAND_LONG.
//! Out: [`Radio::send`] drops (and counts) a message rather than block when the
//! UART buffer is full.

pub mod mavlink;

use crate::core::{Duration, Health, Instant};
use crate::drivers::{ByteStream, Slot};
use crate::messages::{RadioStats, RcSample, RC_CHANNELS};
use mavlink::{Frame, Parser, MAX_FRAME};

#[derive(Clone, Copy, Debug)]
pub struct RadioConfig {
    pub baud: i32,
    pub system_id: i32,
    pub component_id: i32,
    pub max_bytes_per_poll: i32,
}
impl Default for RadioConfig {
    fn default() -> Self {
        Self {
            baud: 460_800,
            system_id: 1,
            component_id: 1,
            max_bytes_per_poll: 512,
        }
    }
}
crate::impl_params!(RadioConfig {
    baud: Int "radio.baud" [9600, 2000000] RESTART "UART baud",
    system_id: Int "radio.sysid" [1, 254] REBOOT "our MAVLink system id",
});

const GCS_TIMEOUT: Duration = Duration::from_ms(3000);

fn plausible_stick(us: u16) -> bool {
    (800..=2200).contains(&us)
}

#[derive(Default)]
pub struct Radio {
    pub health: Health,
    pub slot: Slot<RcSample>,
    parser: Parser,
    seq: u8,
    rx_msgs: u32,
    tx_msgs: u32,
    tx_drops: u32,
    rssi: u8,
    remrssi: u8,
    gcs_seen: Option<Instant>,
    last_rc: Option<Instant>,
    config: RadioConfig,
}

crate::sensor_device_info!(Radio, "radio", RcSample, 1500);

impl Radio {
    pub fn new() -> Self {
        Self {
            rssi: 255,
            remrssi: 255,
            ..Default::default()
        }
    }

    /// Stores the config; applies at the next `begin()`.
    pub fn configure(&mut self, config: &RadioConfig) {
        self.config = *config;
    }

    pub fn begin<U: ByteStream>(&mut self, uart: &mut U, now: Instant) {
        self.parser = Parser::default();
        self.slot = Slot::default();
        self.last_rc = None;
        self.gcs_seen = None;
        self.rssi = 255;
        self.remrssi = 255;
        self.health.starting(now);
        uart.set_baud(self.config.baud as u32);
    }

    pub fn system_id(&self) -> u8 {
        self.config.system_id as u8
    }
    pub fn component_id(&self) -> u8 {
        self.config.component_id as u8
    }
    pub fn last_rc(&self) -> Option<Instant> {
        self.last_rc
    }

    /// Reads what's waiting and returns the next decoded frame, if any.
    /// Call in a loop until it returns None (bounded by `max_bytes_per_poll`).
    pub fn poll<U: ByteStream>(
        &mut self,
        uart: &mut U,
        now: Instant,
        budget: &mut i32,
    ) -> Option<Frame> {
        while *budget < self.config.max_bytes_per_poll {
            let c = uart.read_byte()?;
            *budget += 1;
            if let Some(frame) = self.parser.feed(c) {
                self.handle(&frame, now);
                return Some(frame);
            }
        }
        None
    }

    /// Updates RC/link state from one frame (public for tests).
    pub fn handle(&mut self, f: &Frame, now: Instant) {
        self.rx_msgs += 1;
        match f.msgid {
            mavlink::id::HEARTBEAT => {
                if mavlink::decode_heartbeat_type(&f.payload) == mavlink::MAV_TYPE_GCS {
                    self.gcs_seen = Some(now);
                }
            }
            mavlink::id::RC_CHANNELS_OVERRIDE => {
                // ELRS Target SysID must match radio.sysid; zero is broadcast.
                let rc = mavlink::decode_rc_override(&f.payload);
                if rc.target_system != 0 && rc.target_system != self.system_id() {
                    return;
                }
                if !rc.ch[..4].iter().all(|&c| plausible_stick(c)) {
                    self.health.error(50);
                    return;
                }
                let previous = self.slot.latest().ch;
                let mut ch = [0u16; RC_CHANNELS];
                for i in 0..RC_CHANNELS {
                    ch[i] = if plausible_stick(rc.ch[i]) {
                        rc.ch[i]
                    } else {
                        previous[i]
                    };
                }
                self.last_rc = Some(now);
                self.slot
                    .publish(RcSample { t: now, ch }, now, &mut self.health);
            }
            mavlink::id::RADIO_STATUS => {
                let (rssi, remrssi) = mavlink::decode_radio_status(&f.payload);
                self.rssi = rssi;
                self.remrssi = remrssi;
                self.health.sample_ok(now); // the receiver is alive even without sticks
            }
            _ => {}
        }
    }

    pub fn send<U: ByteStream>(&mut self, uart: &mut U, msgid: u32, payload: &[u8]) -> bool {
        let mut frame = [0u8; MAX_FRAME];
        let n = mavlink::encode(
            self.seq,
            self.config.system_id as u8,
            self.config.component_id as u8,
            msgid,
            payload,
            &mut frame,
        );
        if n == 0 || uart.write_space() < n {
            self.tx_drops += 1;
            return false;
        }
        if uart.write(&frame[..n]) != n {
            self.tx_drops += 1;
            return false;
        }
        self.seq = self.seq.wrapping_add(1);
        self.tx_msgs += 1;
        true
    }

    pub fn stats(&self, now: Instant) -> RadioStats {
        RadioStats {
            t: now,
            rx_msgs: self.rx_msgs,
            rx_drops: self.parser.crc_errors,
            tx_msgs: self.tx_msgs,
            tx_drops: self.tx_drops,
            rssi: self.rssi,
            remrssi: self.remrssi,
            gcs_seen: self.gcs_seen.is_some_and(|t| now - t < GCS_TIMEOUT),
        }
    }
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
