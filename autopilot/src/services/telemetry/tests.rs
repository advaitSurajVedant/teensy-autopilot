//! Tests for MAVLink telemetry and ground-station handling. PC: `python tools/test.py telemetry`.
//! Teensy: `python tools/test.py telemetry --board`.
use super::*;
use crate::drivers::radio::{tests::golden, RadioConfig};
use crate::testkit::prelude::*;

crate::cases!("services/telemetry":
    parameter_read_round_trip_between_endpoints,
    param_set_changes_the_value_and_replies,
    arm_command_becomes_an_event,
    heartbeat_goes_out_every_second,
);

#[derive(Default)]
struct Demo {
    kp: f32,
}
crate::impl_params!(Demo { kp: Float "stab.roll_kp" [0, 10] LIVE "roll P" });

fn radio(uart: &mut FakeUart) -> Radio {
    let mut r = Radio::new();
    r.configure(&RadioConfig::default());
    r.begin(uart, ms(0));
    r
}

/// Feeds the received bytes through the radio into telemetry; returns the last event.
fn receive(tel: &mut Telemetry, radio: &mut Radio, uart: &mut FakeUart, params: &mut Demo) -> Option<Event> {
    let mut event = None;
    let mut budget = 0;
    while let Some(f) = radio.poll(uart, ms(0), &mut budget) {
        event = tel.on_frame(&f, radio, uart, params).or(event);
    }
    event
}

/// The frames the driver sent, decoded.
fn sent(uart: &FakeUart, msgid: u32) -> Option<mavlink::Frame> {
    let mut p = mavlink::Parser::default();
    uart.tx.iter().filter_map(|&b| p.feed(b)).find(|f| f.msgid == msgid)
}

fn param_set_changes_the_value_and_replies() -> TestResult {
    let mut uart = FakeUart::new();
    let mut radio = radio(&mut uart);
    let mut params = Demo { kp: 0.8 };
    let mut tel = Telemetry::default();
    uart.feed(&golden("param_set")); // stab.roll_kp = 1.5, from a ground station
    receive(&mut tel, &mut radio, &mut uart, &mut params);
    ensure_eq!(params.kp, 1.5);
    let reply = some!(sent(&uart, id::PARAM_VALUE));
    let (value, name) = mavlink::decode_param_value(&reply.payload);
    ensure_eq!((value, name.as_str()), (1.5, "stab.roll_kp"));
    Ok(())
}

fn arm_command_becomes_an_event() -> TestResult {
    let mut uart = FakeUart::new();
    let mut radio = radio(&mut uart);
    let mut params = Demo::default();
    let mut tel = Telemetry::default();
    uart.feed(&golden("command_long")); // MAV_CMD_COMPONENT_ARM_DISARM, param1 = 1
    let event = receive(&mut tel, &mut radio, &mut uart, &mut params);
    ensure_eq!(event, Some(Event::ArmRequest));
    ensure!(sent(&uart, id::COMMAND_ACK).is_some(), "the command is acknowledged");
    Ok(())
}

fn heartbeat_goes_out_every_second() -> TestResult {
    let mut uart = FakeUart::new();
    let mut radio = radio(&mut uart);
    let params = Demo::default();
    let mut tel = Telemetry::default();
    let cfg = TelemetryConfig::default();
    let (s, c) = (VehicleState::default(), ControlStatus::default());
    let mut heartbeats = 0;
    for t in (0..=3000).step_by(10) {
        uart.tx.clear();
        tel.tick(ms(t), &cfg, &mut radio, &mut uart, &params, &s, &c, 0);
        let mut p = mavlink::Parser::default();
        heartbeats += uart.tx.iter().filter_map(|&b| p.feed(b)).filter(|f| f.msgid == id::HEARTBEAT).count();
    }
    ensure_eq!(heartbeats, 4); // at 0, 1, 2 and 3 s
    Ok(())
}

fn parameter_read_round_trip_between_endpoints() -> TestResult {
    let mut flight_uart = FakeUart::new();
    let mut flight = radio(&mut flight_uart);
    let mut ground_uart = FakeUart::new();
    let mut ground = Radio::new();
    ground.configure(&RadioConfig { system_id: 255, component_id: 190, ..Default::default() });
    let mut request = [0u8; 20];
    request[..2].copy_from_slice(&(-1i16).to_le_bytes());
    request[2] = 1;
    request[3] = 1;
    request[4..16].copy_from_slice(b"stab.roll_kp");
    ensure!(ground.send(&mut ground_uart, id::PARAM_REQUEST_READ, &request));
    flight_uart.feed(&ground_uart.tx);
    let mut params = Demo { kp: 0.75 };
    let mut tel = Telemetry::default();
    ensure!(receive(&mut tel, &mut flight, &mut flight_uart, &mut params).is_none());
    ground_uart.feed(&flight_uart.tx);
    let mut budget = 0;
    let reply = some!(ground.poll(&mut ground_uart, ms(10), &mut budget));
    ensure_eq!(reply.msgid, id::PARAM_VALUE);
    let (value, name) = mavlink::decode_param_value(&reply.payload);
    ensure_eq!((value, name.as_str()), (0.75, "stab.roll_kp"));
    ensure_eq!(params.kp, 0.75);
    Ok(())
}
