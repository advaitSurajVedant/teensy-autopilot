//! Tests for the USB console. PC: `python tools/test.py console`. Teensy: `python tools/test.py console --board`.
use super::*;
use crate::testkit::prelude::*;

crate::cases!("services/console": set_is_recorded_and_checked, other_commands_go_to_the_firmware, log_off_stops_data_lines);

#[derive(Default)]
struct P {
    osr: i32,
}
crate::impl_params!(P { osr: Int "baro.osr" [256, 4096] RESTART "osr" });

fn console() -> Console {
    Console::new(FirmwareInfo { name: "test", language: "rust", version: "1" })
}

fn us(v: u64) -> Instant {
    Instant::from_us(v)
}

fn set_is_recorded_and_checked() -> TestResult {
    let mut p = P { osr: 4096 };
    let mut c = console();
    let mut log = CaptureLog::default();
    let devices = [("baro", Health::default())];
    let mut ctx = Context { params: &mut p, devices: &devices, schemas: &[("baro", "pressure_pa,temp_c")], help: &[] };
    let mut line = None;
    for b in b"set baro.osr 1024\n" {
        if let Some(l) = c.feed(*b) {
            line = Some(l);
        }
    }
    let line = some!(line);
    ensure!(matches!(c.execute(&line, us(500), &mut ctx, &mut log), Outcome::Done));
    ensure!(log.contains("#cmd,500,set baro.osr 1024"), "every command is echoed");
    ensure!(log.contains("#param_set,500,baro.osr,1024"), "every change is recorded");
    ensure!(log.contains("restart"), "says when it applies");
    c.execute("set baro.osr 3", us(600), &mut ctx, &mut log);
    ensure!(log.contains("#error,set baro.osr: out of range"));
    c.execute("schema", us(900), &mut ctx, &mut log);
    ensure!(log.contains("#schema,baro,t_us,pressure_pa,temp_c"));
    let _ = ctx;
    ensure_eq!(p.osr, 1024);
    Ok(())
}

fn other_commands_go_to_the_firmware() -> TestResult {
    let mut p = P::default();
    let mut c = console();
    let mut log = CaptureLog::default();
    let mut ctx = Context { params: &mut p, devices: &[], schemas: &[], help: &[] };
    ensure!(matches!(c.execute("restart baro", us(1), &mut ctx, &mut log), Outcome::Restart("baro")));
    match c.execute("frob 1 2", us(2), &mut ctx, &mut log) {
        Outcome::Command(args) => ensure_eq!(args.as_slice(), &["frob", "1", "2"]),
        _ => ensure!(false, "frob should be handed to the firmware"),
    }
    Ok(())
}

fn log_off_stops_data_lines() -> TestResult {
    let mut p = P::default();
    let mut c = console();
    let mut log = CaptureLog::default();
    let mut ctx = Context { params: &mut p, devices: &[], schemas: &[], help: &[] };
    ensure!(c.data_logging_enabled());
    c.execute("log off", us(1), &mut ctx, &mut log);
    ensure!(!c.data_logging_enabled());
    c.execute("log on", us(2), &mut ctx, &mut log);
    ensure!(c.data_logging_enabled());
    Ok(())
}
