//! ELRS receiver (RadioMaster XR1 Nano) in MAVLink mode on a UART.
//!
//! In: RC_CHANNELS_OVERRIDE -> [`RcSample`], RADIO_STATUS -> link quality, a
//! ground-station HEARTBEAT -> `gcs_seen`. Every decoded frame is also returned
//! from [`Radio::poll`] so the telemetry service can answer PARAM_* / COMMAND_LONG.
//! Out: [`Radio::send`] drops (and counts) a message rather than block when the
//! UART buffer is full.

pub mod mavlink;

use crate::core::{elapsed, Health};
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

const GCS_TIMEOUT_MS: u32 = 3000;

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
    gcs_seen_ms: Option<u32>,
    last_rc_ms: Option<u32>,
    system_id: u8,
    component_id: u8,
}

crate::sensor_device_info!(Radio, "radio", RcSample, 1500);

impl Radio {
    pub fn new() -> Self {
        Self {
            rssi: 255,
            remrssi: 255,
            system_id: 1,
            component_id: 1,
            ..Default::default()
        }
    }

    pub fn begin<U: ByteStream>(&mut self, uart: &mut U, config: &RadioConfig, now: u32) {
        self.health.starting(now);
        self.system_id = config.system_id as u8;
        self.component_id = config.component_id as u8;
        uart.set_baud(config.baud as u32);
    }

    pub fn system_id(&self) -> u8 {
        self.system_id
    }
    pub fn component_id(&self) -> u8 {
        self.component_id
    }
    pub fn last_rc_ms(&self) -> Option<u32> {
        self.last_rc_ms
    }

    /// Reads what's waiting and returns the next decoded frame, if any.
    /// Call in a loop until it returns None (bounded by `max_bytes_per_poll`).
    pub fn poll<U: ByteStream>(
        &mut self,
        uart: &mut U,
        config: &RadioConfig,
        now: u32,
        budget: &mut i32,
    ) -> Option<Frame> {
        while *budget < config.max_bytes_per_poll {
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
    pub fn handle(&mut self, f: &Frame, now: u32) {
        self.rx_msgs += 1;
        match f.msgid {
            mavlink::id::HEARTBEAT => {
                if mavlink::decode_heartbeat_type(&f.payload) == mavlink::MAV_TYPE_GCS {
                    self.gcs_seen_ms = Some(now);
                }
            }
            mavlink::id::RC_CHANNELS_OVERRIDE => {
                // ELRS fills in the target ids itself, so any target is accepted.
                let rc = mavlink::decode_rc_override(&f.payload);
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
                self.last_rc_ms = Some(now);
                self.slot
                    .publish(RcSample { t_ms: now, ch }, now, &mut self.health);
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
            self.system_id,
            self.component_id,
            msgid,
            payload,
            &mut frame,
        );
        if n == 0 || uart.write_space() < n {
            self.tx_drops += 1;
            return false;
        }
        uart.write(&frame[..n]);
        self.seq = self.seq.wrapping_add(1);
        self.tx_msgs += 1;
        true
    }

    pub fn stats(&self, now: u32) -> RadioStats {
        RadioStats {
            t_ms: now,
            rx_msgs: self.rx_msgs,
            rx_drops: self.parser.crc_errors,
            tx_msgs: self.tx_msgs,
            tx_drops: self.tx_drops,
            rssi: self.rssi,
            remrssi: self.remrssi,
            gcs_seen: self
                .gcs_seen_ms
                .is_some_and(|t| elapsed(now, t) < GCS_TIMEOUT_MS),
        }
    }
}
