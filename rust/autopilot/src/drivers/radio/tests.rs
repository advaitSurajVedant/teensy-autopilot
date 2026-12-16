//! Tests for the radio (ELRS / MAVLink) driver. PC: `python tools/test.py radio`.
//! Teensy (logic + real receiver): `python tools/test.py radio --board`.
//! Full bring-up with a report: `python tools/bench.py run radio`.
//!
//! The golden frames were made by the official MAVLink C library (mavlink/c_library_v2
//! @ 8d23865, the version the C++ version uses) with seq = 0, so our encoder and parser
//! are checked byte for byte against it.
use super::mavlink::{self, Parser, MAX_FRAME};
use super::*;
use crate::testkit::prelude::*;

crate::cases!("drivers/radio":
    short_write_is_counted_as_a_drop,
    signed_valid_crc_is_not_authenticated,
    restart_discards_partial_frame_and_old_rc,
    signed_maximum_frame_is_bounded_and_rejected,
    duplex_endpoints_exchange_heartbeat_and_rc,
    poll_budget_preserves_fragmented_frames,
    other_vehicle_rc_is_ignored,
    decodes_rc_and_rejects_ignore_values,
    send_drops_instead_of_blocking,
    encoder_matches_c_library,
    parser_decodes_c_library_frames,
    board_test_passes_on_a_fake_receiver;
    on_board: receives_rc_from_the_transmitter,
);

/// Frames from the official C library, by message name. Also used by the telemetry tests.
pub const GOLDEN: &[(&str, &str)] = include!("golden_frames.inc");

pub type Bytes = heapless::Vec<u8, MAX_FRAME>;

/// One golden frame's bytes (empty if there is none by that name).
pub fn golden(name: &str) -> Bytes {
    let h = GOLDEN.iter().find(|(n, _)| *n == name).map(|(_, h)| *h).unwrap_or("");
    hex(h)
}

fn frame_of(seq: u8, sys: u8, comp: u8, msgid: u32, w: &mavlink::Writer) -> Bytes {
    let mut out = [0u8; MAX_FRAME];
    let n = mavlink::encode(seq, sys, comp, msgid, w.as_slice(), &mut out);
    let mut f = Bytes::new();
    let _ = f.extend_from_slice(&out[..n]);
    f
}

fn decodes_rc_and_rejects_ignore_values() -> TestResult {
    let mut uart = FakeUart::new();
    let mut radio = Radio::new();
    radio.configure(&RadioConfig::default());
    radio.begin(&mut uart, ms(0));
    let w = mavlink::rc_channels_override(1, 1, [1500, 1600, 1100, 1400, 1900, 1000, 0, 65535]);
    uart.feed(&frame_of(0, 255, 0, mavlink::id::RC_CHANNELS_OVERRIDE, &w));
    let mut budget = 0;
    while radio.poll(&mut uart, ms(10), &mut budget).is_some() {}
    let rc = some!(radio.slot.take());
    ensure_eq!((rc.ch[1], rc.ch[4], rc.ch[6]), (1600, 1900, 1000));

    // All channels "ignore" (0): not an RC sample.
    let w = mavlink::rc_channels_override(1, 1, [0; 8]);
    uart.feed(&frame_of(1, 255, 0, mavlink::id::RC_CHANNELS_OVERRIDE, &w));
    let mut budget = 0;
    while radio.poll(&mut uart, ms(20), &mut budget).is_some() {}
    ensure!(radio.slot.take().is_none());
    Ok(())
}

fn send_drops_instead_of_blocking() -> TestResult {
    let mut uart = FakeUart::new();
    let mut radio = Radio::new();
    let hb = mavlink::heartbeat(0, 1, 0, 0, 0);
    ensure!(radio.send(&mut uart, mavlink::id::HEARTBEAT, hb.as_slice()));
    uart.space = 3; // UART buffer almost full
    ensure!(!radio.send(&mut uart, mavlink::id::HEARTBEAT, hb.as_slice()));
    ensure_eq!(radio.stats(ms(0)).tx_drops, 1);
    Ok(())
}

fn encoder_matches_c_library() -> TestResult {
    use mavlink::id;
    use mavlink::*;
    let ours: [(&str, Bytes); 10] = [
        ("heartbeat", frame_of(0, 1, 1, id::HEARTBEAT,
            &heartbeat(3, MAV_TYPE_FIXED_WING, MAV_AUTOPILOT_GENERIC, 129, MAV_STATE_ACTIVE))),
        ("sys_status", frame_of(0, 1, 1, id::SYS_STATUS,
            &sys_status(65593, 65593, 57, 123, u16::MAX, -1, -1))),
        ("attitude", frame_of(0, 1, 1, id::ATTITUDE,
            &attitude(123_456, 0.1, -0.2, 3.0, 0.01, 0.02, -0.03))),
        ("global_position_int", frame_of(0, 1, 1, id::GLOBAL_POSITION_INT,
            &global_position_int(1000, 481_173_000, 115_166_667, 545_400, 12_345, 8440))),
        ("vfr_hud", frame_of(0, 1, 1, id::VFR_HUD, &vfr_hud(12.5, 11.0, 271, 55, 100.25, 0.0))),
        ("gps_raw_int", frame_of(0, 1, 1, id::GPS_RAW_INT,
            &gps_raw_int(5_000_000, GPS_FIX_TYPE_3D_FIX, 481_173_000, 115_166_667, 545_400, 1152, 8440, 255))),
        ("param_value", frame_of(0, 1, 1, id::PARAM_VALUE,
            &param_value("stab.roll_kp", 0.8, MAV_PARAM_TYPE_REAL32, 150, 42))),
        ("command_ack", frame_of(0, 1, 1, id::COMMAND_ACK, &command_ack(400, 0, 255, 190))),
        ("rc_channels_override", frame_of(0, 255, 190, id::RC_CHANNELS_OVERRIDE,
            &rc_channels_override(1, 1, [1500, 1600, 1100, 1400, 1900, 1000, 1000, 1000]))),
        ("param_set", frame_of(0, 255, 190, id::PARAM_SET,
            &param_set(1, 1, "stab.roll_kp", 1.5, MAV_PARAM_TYPE_REAL32))),
    ];
    for (name, frame) in ours.iter() {
        let reference = golden(name);
        ensure!(!reference.is_empty(), "no golden frame called {}", name);
        ensure!(*frame == reference, "{} differs from the C library", name);
    }
    Ok(())
}

fn parser_decodes_c_library_frames() -> TestResult {
    let mut p = Parser::default();
    let mut decoded = 0;
    for (name, h) in GOLDEN {
        let mut got = None;
        for b in hex::<MAX_FRAME>(h) {
            if let Some(f) = p.feed(b) {
                got = Some(f);
            }
        }
        let f = some!(got);
        decoded += 1;
        match *name {
            "radio_status" => ensure_eq!(mavlink::decode_radio_status(&f.payload), (200, 180)),
            "command_long" => {
                let c = mavlink::decode_command_long(&f.payload);
                ensure_eq!((c.command, c.target_system, c.param1), (400, 1, 1.0));
            }
            "param_set" => {
                let s = mavlink::decode_param_set(&f.payload);
                ensure_eq!((s.id.as_str(), s.value, s.target_system), ("stab.roll_kp", 1.5, 1));
            }
            "rc_channels_override" => {
                ensure_eq!(mavlink::decode_rc_override(&f.payload).ch[1], 1600)
            }
            _ => {}
        }
    }
    ensure_eq!(decoded, GOLDEN.len());
    ensure_eq!(p.crc_errors, 0);

    // A corrupted byte is caught by the CRC.
    let mut bad = golden("attitude");
    bad[12] ^= 0xFF;
    for b in bad {
        ensure!(p.feed(b).is_none());
    }
    ensure_eq!(p.crc_errors, 1);
    Ok(())
}

// ---------------------------------------------------------------- on the board

/// The real ELRS receiver sends MAVLink on Serial1 and the sticks arrive as RC.
/// Needs the transmitter on and bound (receiver LED solid).
fn receives_rc_from_the_transmitter(board: &mut Board) -> TestResult {
    let mut radio = Radio::new();
    radio.configure(&RadioConfig::default());
    radio.begin(&mut board.radio, (board.now)());
    let got_rc = board.poll_for(3000, |b, now| {
        let mut budget = 0;
        while radio.poll(&mut b.radio, now, &mut budget).is_some() {}
        radio.last_rc().is_some()
    });
    let stats = radio.stats((board.now)());
    ensure!(
        stats.rx_msgs > 0,
        "no MAVLink: receiver TX -> pin 0, MAVLink output, 460800 baud? ({} bad frames)",
        stats.rx_drops
    );
    ensure!(got_rc, "MAVLink arrives but no RC: is the transmitter on and bound?");
    let ch = radio.slot.latest().ch;
    ensure!(ch[..4].iter().all(|c| (900..=2100).contains(c)), "sticks {:?}", &ch[..4]);
    Ok(())
}

fn board_test_passes_on_a_fake_receiver() -> TestResult {
    let mut sim = simulate(|_, _, _| false);
    sim.radio.feed(&golden("rc_channels_override"));
    sim.run(receives_rc_from_the_transmitter)
}

fn drain(radio: &mut Radio, uart: &mut FakeUart, now: Instant) {
    let mut budget = 0;
    while radio.poll(uart, now, &mut budget).is_some() {}
}

fn restart_discards_partial_frame_and_old_rc() -> TestResult {
    let mut r = Radio::new();
    let mut u = FakeUart::new();
    u.feed(&golden("rc_channels_override"));
    drain(&mut r, &mut u, ms(10));
    ensure!(r.last_rc().is_some());
    u.feed(&golden("heartbeat")[..8]);
    drain(&mut r, &mut u, ms(11));
    r.begin(&mut u, ms(12));
    ensure!(r.last_rc().is_none());
    ensure!(r.slot.take().is_none());
    u.feed(&golden("rc_channels_override"));
    drain(&mut r, &mut u, ms(13));
    ensure_eq!(r.last_rc(), Some(ms(13)));
    Ok(())
}

fn signed_maximum_frame_is_bounded_and_rejected() -> TestResult {
    let mut p = Parser::default();
    // Maximum payload plus the 13-byte signature must not overrun the parser.
    let mut wire = [0u8; 280];
    wire[0] = mavlink::STX_V2;
    wire[1] = 255;
    wire[2] = 1;
    for byte in wire { ensure!(p.feed(byte).is_none()); }
    let mut got = false;
    for byte in golden("heartbeat") { got |= p.feed(byte).is_some(); }
    ensure!(got, "parser must recover at next frame");
    Ok(())
}

fn duplex_endpoints_exchange_heartbeat_and_rc() -> TestResult {
    let mut flight = Radio::new();
    let mut ground = Radio::new();
    ground.configure(&RadioConfig { system_id: 255, component_id: 190, ..Default::default() });
    let mut a = FakeUart::new();
    let mut b = FakeUart::new();
    flight.begin(&mut a, ms(0));
    ground.begin(&mut b, ms(0));
    ensure_eq!((a.baud, b.baud), (460800, 460800));
    let hb = mavlink::heartbeat(0, mavlink::MAV_TYPE_FIXED_WING, 0, 0, 3);
    ensure!(flight.send(&mut a, mavlink::id::HEARTBEAT, hb.as_slice()));
    b.feed(&a.tx);
    drain(&mut ground, &mut b, ms(1));
    ensure_eq!(ground.stats(ms(1)).rx_msgs, 1);
    let rc = mavlink::rc_channels_override(1, 1, [1500, 1600, 1000, 1400, 1000, 1000, 1000, 1000]);
    ensure!(ground.send(&mut b, mavlink::id::RC_CHANNELS_OVERRIDE, rc.as_slice()));
    a.feed(&b.tx);
    drain(&mut flight, &mut a, ms(2));
    ensure_eq!(some!(flight.slot.take()).ch[2], 1000);
    // Link-status traffic must not create a fresh RC sample after handset loss.
    a.feed(&golden("radio_status"));
    drain(&mut flight, &mut a, ms(3000));
    ensure_eq!(flight.last_rc(), Some(ms(2)));
    ensure!(flight.slot.take().is_none());
    Ok(())
}

fn poll_budget_preserves_fragmented_frames() -> TestResult {
    let mut r = Radio::new();
    r.configure(&RadioConfig { max_bytes_per_poll: 3, ..Default::default() });
    let mut u = FakeUart::new();
    u.feed(&golden("rc_channels_override"));
    for t in 0..40 {
        let mut budget = 0;
        while r.poll(&mut u, ms(t), &mut budget).is_some() {}
        ensure!(budget <= 3);
    }
    ensure!(r.slot.take().is_some());
    Ok(())
}

fn other_vehicle_rc_is_ignored() -> TestResult {
    let mut r = Radio::new();
    let mut u = FakeUart::new();
    let w = mavlink::rc_channels_override(42, 1, [1500; 8]);
    u.feed(&frame_of(0, 255, 190, mavlink::id::RC_CHANNELS_OVERRIDE, &w));
    drain(&mut r, &mut u, ms(0));
    ensure!(r.slot.take().is_none());
    ensure!(r.last_rc().is_none());
    Ok(())
}

fn short_write_is_counted_as_a_drop() -> TestResult {
    let mut u = FakeUart::new();
    for _ in 0..4095 { let _ = u.tx.push(0); }
    let mut r = Radio::new();
    let hb = mavlink::heartbeat(0, 1, 0, 0, 0);
    ensure!(!r.send(&mut u, mavlink::id::HEARTBEAT, hb.as_slice()));
    ensure_eq!(r.stats(ms(0)).tx_msgs, 0);
    ensure_eq!(r.stats(ms(0)).tx_drops, 1);
    Ok(())
}

fn signed_valid_crc_is_not_authenticated() -> TestResult {
    let mut wire = golden("rc_channels_override");
    wire[2] = 1;
    let n = wire.len();
    let mut crc = 0xFFFF;
    for &byte in &wire[1..n-2] { crc = mavlink::crc_accumulate(byte, crc); }
    crc = mavlink::crc_accumulate(124, crc);
    wire[n-2..n].copy_from_slice(&crc.to_le_bytes());
    let mut p = Parser::default();
    for byte in wire { ensure!(p.feed(byte).is_none()); }
    for _ in 0..13 { ensure!(p.feed(0).is_none()); }
    ensure_eq!(p.unknown, 1);
    Ok(())
}
