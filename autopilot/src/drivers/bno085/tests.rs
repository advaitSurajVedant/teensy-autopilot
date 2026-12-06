//! Tests for the BNO085 IMU driver and its SHTP protocol. PC: `python tools/test.py bno085`.
//! Teensy (logic + real sensor): `python tools/test.py bno085 --board`.
//! Full bring-up with a report: `python tools/bench.py run imu`.
use core::cell::RefCell;

use super::*;
use crate::drivers::{DeviceInfo, I2cDevice, I2cDriver};
use crate::testkit::prelude::*;

crate::cases!("drivers/bno085":
    mode_changes_disable_inactive_report,
    ignores_queued_inactive_rotation,
    gyro_only_does_not_mask_missing_orientation,
    shtp_reports_decode,
    resets_configures_and_publishes,
    large_boot_packet_is_fully_drained_in_small_reads,
    report_chunks_are_reassembled_without_repeated_headers,
    board_test_passes_on_a_fake_chip;
    on_board: gives_a_unit_quaternion,
);

type Bytes = heapless::Vec<u8, 64>;

fn report_chunks_are_reassembled_without_repeated_headers() -> TestResult {
    let consumed = core::cell::Cell::new(0usize);
    let mut bus = FakeI2c::new(|_, _, r| {
        let offset = consumed.get();
        r[..4].copy_from_slice(&shtp::header((64 - offset) as u16, CHANNEL_REPORTS, 0));
        for (i, byte) in r[4..].iter_mut().enumerate() {
            *byte = (offset + i) as u8;
        }
        consumed.set(offset + r.len() - 4);
        true
    });
    let mut buffer = [0; MAX_READ];
    ensure_eq!(Bno085::new().read_packet(&mut bus, &mut buffer), Ok(Some((CHANNEL_REPORTS, 60))));
    ensure_eq!(consumed.get(), 60);
    for i in 0..60 {
        ensure_eq!(buffer[i + 4], i as u8);
    }
    Ok(())
}

fn large_boot_packet_is_fully_drained_in_small_reads() -> TestResult {
    let consumed = core::cell::Cell::new(0usize);
    let mut bus = FakeI2c::new(|addr, w, r| {
        if addr != 0x4A || !w.is_empty() || r.len() < 4 || r.len() > 32 {
            return false;
        }
        let remaining = 272 - consumed.get(); // real boot advertisement was 276 bytes
        r[..4].copy_from_slice(&shtp::header((remaining + 4) as u16, 0, 0));
        r[4..].fill(0xAA);
        consumed.set(consumed.get() + r.len() - 4);
        true
    });
    let mut imu = Bno085::new();
    let mut buffer = [0; MAX_READ];
    ensure_eq!(imu.read_packet(&mut bus, &mut buffer), Ok(Some((0xFF, 0))));
    ensure_eq!(consumed.get(), 272);
    Ok(())
}

/// A rotation-vector report (quaternion in Q14), as the chip sends it.
fn rotation_report(w: f32, x: f32, y: f32, z: f32) -> Bytes {
    let q = |v: f32| ((v * 16384.0) as i16).to_le_bytes();
    let mut r = Bytes::new();
    let _ = r.extend_from_slice(&[shtp::ROTATION_VECTOR, 0, 3, 0]);
    for v in [x, y, z, w] {
        let _ = r.extend_from_slice(&q(v));
    }
    let _ = r.extend_from_slice(&[0, 0]); // accuracy estimate
    r
}

fn shtp_reports_decode() -> TestResult {
    let mut payload = Bytes::new();
    let _ = payload.extend_from_slice(&[0xFB, 0, 0, 0, 0]); // base timestamp
    let _ = payload.extend_from_slice(&[shtp::GYROSCOPE_CALIBRATED, 0, 0, 0]);
    let _ = payload.extend_from_slice(&256i16.to_le_bytes()); // 0.5 rad/s in Q9
    let _ = payload.extend_from_slice(&0i16.to_le_bytes());
    let _ = payload.extend_from_slice(&(-512i16).to_le_bytes());
    let _ = payload.extend_from_slice(&rotation_report(1.0, 0.0, 0.0, 0.0));
    let mut reports = shtp::Reports::new(&payload);
    ensure_eq!(reports.next(), Some(shtp::Report::Gyro { x: 0.5, y: 0.0, z: -1.0 }));
    match some!(reports.next()) {
        shtp::Report::Rotation { w, status, .. } => {
            ensure!((w - 1.0).abs() < 1e-3 || (w + 1.0).abs() < 1e-3, "w = {w}");
            ensure_eq!(status, 3);
        }
        other => ensure!(false, "expected a rotation report, got {:?}", other),
    }
    ensure!(reports.next().is_none());
    ensure_eq!(shtp::parse_header(&[0x15, 0x80, 3, 7]), (0x15, true, 3));
    let f = shtp::set_feature(shtp::ROTATION_VECTOR, 10_000);
    ensure_eq!(&f[..2], &[0xFD, 0x05]);
    ensure_eq!(&f[5..9], &10_000u32.to_le_bytes());
    Ok(())
}

/// Simulated BNO085: records commands, then serves one report packet per read.
#[derive(Default)]
struct Chip {
    writes: heapless::Vec<Bytes, 16>,
    pending: Bytes,
}

fn resets_configures_and_publishes() -> TestResult {
    let chip = RefCell::new(Chip::default());
    let mut bus = FakeI2c::new(|addr, w, r| {
        if addr != 0x4A {
            return false;
        }
        let mut c = chip.borrow_mut();
        if !w.is_empty() {
            let _ = c.writes.push(Bytes::from_slice(w).unwrap_or_default());
            return true;
        }
        if c.pending.is_empty() {
            r.fill(0); // header with length 0: nothing waiting
            return true;
        }
        let n = r.len().min(c.pending.len());
        r[..n].copy_from_slice(&c.pending[..n]);
        if r.len() > 4 {
            c.pending.clear(); // the full packet was read
        }
        true
    });
    let mut imu = Bno085::new();
    imu.configure(&Bno085Config::default());
    imu.begin(ms(0));
    for t in 0..400 {
        imu.poll(&mut bus, ms(t));
    }
    {
        let c = chip.borrow();
        ensure_eq!(some!(c.writes.first()).as_slice(), &[5, 0, 1, 0, 1]); // soft reset, channel 1
        let mut features: heapless::Vec<u8, 8> = heapless::Vec::new();
        for w in c.writes.iter().filter(|w| w.len() == 21 && w[2] == 2) {
            let _ = features.push(w[5]);
        }
        ensure_eq!(features.as_slice(), &[shtp::GAME_ROTATION_VECTOR, shtp::ROTATION_VECTOR, shtp::GYROSCOPE_CALIBRATED]);
    }
    let h = libm::sqrtf(0.5);
    let packet = rotation_report(h, 0.0, 0.0, h);
    let mut full = Bytes::new();
    let _ = full.extend_from_slice(&shtp::header((packet.len() + 4) as u16, shtp::CHANNEL_REPORTS, 0));
    let _ = full.extend_from_slice(&packet);
    chip.borrow_mut().pending = full;
    let next = imu.poll(&mut bus, ms(400)); // checks every interval/4 = 2.5 ms
    imu.poll(&mut bus, next);
    let s = some!(imu.slot.take());
    ensure!((s.qw - h).abs() < 1e-3 && (s.qz - h).abs() < 1e-3, "got {:?}", s);
    ensure!(imu.health().ok());

    // `restart imu` from the console on a running IMU: a full soft reset again,
    // not just the settings (that is what `begin` does for a rate change).
    chip.borrow_mut().writes.clear();
    imu.restart(ms(500));
    ensure!(!imu.health().ok()); // "starting" until it reports again
    for t in 500..900 {
        imu.poll(&mut bus, ms(t));
    }
    let first = some!(chip.borrow().writes.first()).clone();
    // soft reset on the executable channel (byte 3 is the sequence number, now 1)
    ensure!(first.len() == 5 && first[2] == 1 && first[4] == 1, "first write {:?}", first.as_slice());
    Ok(())
}

// ---------------------------------------------------------------- on the board

/// The real BNO085 answers at 0x4A, resets, takes its configuration and streams
/// orientation. Keep the board still while it runs (1.5 s).
fn gives_a_unit_quaternion(board: &mut Board) -> TestResult {
    let mut imu = Bno085::new();
    imu.configure(&Bno085Config::default());
    let mut samples = 0;
    let mut last = ImuSample::default();
    board.run_i2c(&mut imu, 1500, |i| {
        if let Some(s) = i.slot.take() {
            samples += 1;
            last = s;
        }
    });
    ensure!(samples > 0, "no data: BNO085 not answering at 0x4A (SDA 18, SCL 19, PS0/PS1 low)?");
    ensure!(samples >= 20, "only {samples} samples in 1.5 s");
    ensure!(imu.health.ok(), "health {}", imu.health.state().as_str());
    let norm = libm::sqrtf(last.qw * last.qw + last.qx * last.qx + last.qy * last.qy + last.qz * last.qz);
    ensure_near!(norm, 1.0, 0.02);
    let spin = libm::sqrtf(last.gx * last.gx + last.gy * last.gy + last.gz * last.gz);
    ensure!(spin < 0.2, "{spin} rad/s while it should be still");
    Ok(())
}

/// A BNO085 that, once told which reports to send, has a level-attitude report
/// waiting on every read.
fn board_test_passes_on_a_fake_chip() -> TestResult {
    let mut configured = false;
    simulate(|addr, w, r| {
        if addr != 0x4A {
            return false;
        }
        if !w.is_empty() {
            configured |= w.len() == 21; // a "set feature" command
            return true;
        }
        r.fill(0); // header with length 0: nothing waiting
        if configured {
            let report = rotation_report(1.0, 0.0, 0.0, 0.0);
            let mut packet = Bytes::new();
            let _ = packet.extend_from_slice(&shtp::header((report.len() + 4) as u16, shtp::CHANNEL_REPORTS, 0));
            let _ = packet.extend_from_slice(&report);
            let n = r.len().min(packet.len());
            r[..n].copy_from_slice(&packet[..n]);
        }
        true
    })
    .run(gives_a_unit_quaternion)
}

fn mode_changes_disable_inactive_report() -> TestResult {
    let writes = RefCell::new(heapless::Vec::<Bytes, 16>::new());
    let mut bus = FakeI2c::new(|_, w, _| {
        writes.borrow_mut().push(Bytes::from_slice(w).unwrap()).unwrap();
        true
    });
    let mut imu = Bno085::new();
    for game in [0, 1, 0] {
        writes.borrow_mut().clear();
        imu.config.game_rotation = game;
        ensure!(imu.enable_reports(&mut bus));
        let writes = writes.borrow();
        let active = if game == 0 { shtp::ROTATION_VECTOR } else { shtp::GAME_ROTATION_VECTOR };
        let inactive = if game == 0 { shtp::GAME_ROTATION_VECTOR } else { shtp::ROTATION_VECTOR };
        ensure!(writes.iter().any(|w| w[5] == inactive && w[9..13] == [0; 4]), "old mode not disabled");
        ensure!(writes.iter().any(|w| w[5] == active && w[9..13] == 10_000u32.to_le_bytes()));
    }
    Ok(())
}

fn ignores_queued_inactive_rotation() -> TestResult {
    let mut imu = Bno085::new();
    imu.config.game_rotation = 1;
    imu.handle_reports(&rotation_report(1.0, 0.0, 0.0, 0.0), ms(10));
    ensure!(imu.slot.take().is_none(), "published queued old-mode quaternion");
    let mut game = rotation_report(1.0, 0.0, 0.0, 0.0);
    game[0] = shtp::GAME_ROTATION_VECTOR;
    imu.handle_reports(&game[..12], ms(20));
    ensure!(imu.slot.take().is_some());
    Ok(())
}

fn gyro_only_does_not_mask_missing_orientation() -> TestResult {
    let mut imu = Bno085::new();
    imu.step = Step::Running;
    imu.handle_reports(&[shtp::GYROSCOPE_CALIBRATED, 0, 0, 0, 0, 0, 0, 0, 0, 0], ms(1500));
    let mut bus = FakeI2c::new(|_, _, r| { r.fill(0); true });
    imu.run(&mut bus, ms(1500));
    ensure_eq!(imu.step, Step::Reset);
    Ok(())
}
