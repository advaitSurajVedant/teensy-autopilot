//! Driver protocol tests with fake buses (mirrors the C++ test_drivers.cpp).
mod common;

use autopilot::core::{HealthState, Instant};
use autopilot::drivers::bno085::{shtp, Bno085, Bno085Config};
use autopilot::drivers::gps::{nmea, Gps, GpsConfig};
use autopilot::drivers::ms4525do::{self, Ms4525Config, Ms4525do};
use autopilot::drivers::ms5611::{self, Ms5611, Ms5611Config};
use autopilot::drivers::radio::{mavlink, Radio, RadioConfig};
use autopilot::drivers::{DeviceInfo, I2cDevice, I2cDriver};
use common::*;

fn ms(v: u64) -> Instant {
    Instant::from_ms(v)
}
use std::cell::RefCell;
use std::rc::Rc;

// ---------------------------------------------------------------- MS5611
#[test]
fn ms5611_crc_and_compensation_match_datasheet() {
    assert_eq!(
        ms5611::prom_crc4([0x3132, 0x3334, 0x3536, 0x3738, 0x3940, 0x4142, 0x4344, 0x4500]),
        0xB
    );
    let c = [0, 40127, 36924, 23317, 23282, 33464, 28312, 0];
    let (p, t) = ms5611::compensate(&c, 9_085_466, 8_569_150);
    assert!((t - 20.07).abs() < 1e-3);
    assert!((p - 100_009.0).abs() < 0.5);
}

/// Answers like a real MS5611.
struct FakeBaro {
    prom: [u16; 8],
    last: u8,
    conversion: u8,
    alive: bool,
}
impl FakeBaro {
    fn new() -> Self {
        let mut prom = [0, 40127, 36924, 23317, 23282, 33464, 28312, 0];
        prom[7] |= ms5611::prom_crc4(prom) as u16;
        Self {
            prom,
            last: 0,
            conversion: 0,
            alive: true,
        }
    }
    fn handle(&mut self, addr: u8, w: &[u8], r: &mut [u8]) -> bool {
        if !self.alive || addr != 0x77 {
            return false;
        }
        if let Some(&c) = w.first() {
            self.last = c;
            if c & 0xF0 == 0x40 {
                self.conversion = 1;
            }
            if c & 0xF0 == 0x50 {
                self.conversion = 2;
            }
        }
        if r.len() == 2 {
            r.copy_from_slice(&self.prom[((self.last - 0xA0) / 2) as usize].to_be_bytes());
        } else if r.len() == 3 {
            let v: u32 = if self.conversion == 1 {
                9_085_466
            } else {
                8_569_150
            };
            r.copy_from_slice(&v.to_be_bytes()[1..]);
        }
        true
    }
}

#[test]
fn ms5611_driver_samples_and_recovers_after_unplug() {
    let chip = Rc::new(RefCell::new(FakeBaro::new()));
    let c2 = chip.clone();
    let mut bus = FakeI2c::new(move |a, w, r| c2.borrow_mut().handle(a, w, r));
    let cfg = Ms5611Config::default();
    let mut baro = Ms5611::new();
    baro.configure(&cfg);
    baro.begin(ms(0));
    let mut samples = 0;
    for t in 0..1000 {
        baro.poll(&mut bus, ms(t));
        if baro.slot.take().is_some() {
            samples += 1;
        }
    }
    assert!(samples > 50, "{samples}");
    assert!((baro.slot.latest().pressure_pa - 100_009.0).abs() < 0.5);
    chip.borrow_mut().alive = false;
    for t in 1000..1500 {
        baro.poll(&mut bus, ms(t));
    }
    baro.update_health(ms(1500));
    assert!(!baro.health().ok());
    chip.borrow_mut().alive = true;
    for t in 1500..3000 {
        baro.poll(&mut bus, ms(t));
    }
    baro.update_health(ms(3000));
    assert!(baro.health().ok());
}

#[test]
fn ms5611_rejects_bad_crc() {
    let chip = Rc::new(RefCell::new(FakeBaro::new()));
    chip.borrow_mut().prom[7] ^= 1;
    let c2 = chip.clone();
    let mut bus = FakeI2c::new(move |a, w, r| c2.borrow_mut().handle(a, w, r));
    let cfg = Ms5611Config::default();
    let mut baro = Ms5611::new();
    baro.configure(&cfg);
    baro.begin(ms(0));
    for t in 0..2000 {
        baro.poll(&mut bus, ms(t));
    }
    assert!(baro.slot.take().is_none());
    assert_eq!(baro.health().state(), HealthState::Fault);
}

// ---------------------------------------------------------------- MS4525DO
fn encode4525(counts: u16, temp: u16, status: u8) -> [u8; 4] {
    [
        (status << 6) | ((counts >> 8) as u8 & 0x3F),
        counts as u8,
        (temp >> 3) as u8,
        ((temp & 7) << 5) as u8,
    ]
}

#[test]
fn ms4525_decode_and_airspeed() {
    let mut c = Ms4525Config::default();
    let (s, p, t) = ms4525do::decode(encode4525(8192, 1023, 0), &c);
    assert_eq!(s, ms4525do::Status::Normal);
    assert!(p.abs() < 1.0);
    assert!((t - (1023.0 * 200.0 / 2047.0 - 50.0)).abs() < 0.01);
    let full = encode4525((0.9 * 16383.0) as u16, 0, 0);
    assert!((ms4525do::decode(full, &c).1 - 6894.757).abs() < 2.0);
    c.reverse = 1;
    assert!((ms4525do::decode(full, &c).1 + 6894.757).abs() < 2.0);
    assert_eq!(
        ms4525do::decode(encode4525(8192, 0, 2), &c).0,
        ms4525do::Status::Stale
    );
    assert!((ms4525do::airspeed_from_pressure(61.25, 1.225) - 10.0).abs() < 1e-3);
}

#[test]
fn ms4525_zeroes_at_startup() {
    let counts = Rc::new(RefCell::new(8300u16));
    let c2 = counts.clone();
    let mut bus = FakeI2c::new(move |_, _, r| {
        if r.len() == 4 {
            r.copy_from_slice(&encode4525(*c2.borrow(), 1000, 0));
        }
        true
    });
    let cfg = Ms4525Config {
        zero_samples: 10,
        ..Default::default()
    };
    let mut air = Ms4525do::new();
    air.configure(&cfg);
    air.begin(ms(0));
    for t in 0..=400 {
        air.poll(&mut bus, ms(t));
    }
    assert!(air.zeroed());
    assert!(air.slot.latest().diff_pa.abs() < 0.01);
    *counts.borrow_mut() = 8400;
    for t in 401..=500 {
        air.poll(&mut bus, ms(t));
    }
    assert!(air.slot.latest().diff_pa > 50.0);
    assert!(air.slot.latest().airspeed_mps > 5.0);
}

// ---------------------------------------------------------------- GPS
const GGA: &str = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
const RMC: &str = "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n";

#[test]
fn nmea_parses_and_checks() {
    let mut p = nmea::NmeaParser::default();
    let mut last = None;
    for b in GGA.bytes().chain(RMC.bytes()) {
        if let Some(s) = p.feed(b) {
            last = Some(s);
        }
    }
    assert_eq!(last, Some(nmea::Sentence::Rmc));
    let f = p.fix();
    assert!((f.lat_deg - 48.1173).abs() < 1e-6);
    assert!((f.lon_deg - 11.516_666_667).abs() < 1e-6);
    assert_eq!(f.satellites, 8);
    assert!((f.speed_mps - 22.4 * 0.514444).abs() < 1e-3);
    for b in "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48\r\n".bytes() {
        p.feed(b);
    }
    assert_eq!(p.checksum_errors(), 1);
    assert!((nmea::parse_coordinate("3345.1234", "S") + (33.0 + 45.1234 / 60.0)).abs() < 1e-9);
    assert_eq!(
        nmea::make_command("PMTK220,200").as_str(),
        "$PMTK220,200*2C\r\n"
    );
}

#[test]
fn gps_driver_epochs_and_baud_switching() {
    let mut uart = FakeUart::new();
    let cfg = GpsConfig {
        baud_target: 57600,
        ..Default::default()
    };
    let mut gps = Gps::new();
    gps.configure(&cfg);
    gps.begin(&mut uart, ms(0));
    assert_eq!(uart.baud, 9600);
    assert!(String::from_utf8_lossy(&uart.tx).contains("$PMTK251,57600"));
    gps.poll(&mut uart, ms(200));
    assert_eq!(uart.baud, 57600);
    uart.feed(GGA.as_bytes());
    uart.feed(RMC.as_bytes());
    gps.poll(&mut uart, ms(300));
    let s = gps.slot.take().expect("sample");
    assert_eq!((s.fix, s.satellites), (1, 8));
    gps.poll(&mut uart, ms(310));
    assert!(gps.slot.take().is_none());
    gps.poll(&mut uart, ms(3500)); // silent > 3 s: try the other baud
    assert_eq!(uart.baud, 9600);
}

#[test]
fn gps_without_satellites_still_publishes() {
    // No sky view: RMC arrives with an empty time field. Every one is a sample.
    let mut uart = FakeUart::new();
    let cfg = GpsConfig::default();
    let mut gps = Gps::new();
    gps.configure(&cfg);
    gps.begin(&mut uart, ms(0));
    for t in [100, 300] {
        uart.feed(b"$GNRMC,,V,,,,,,,,,,N*4D\r\n");
        gps.poll(&mut uart, ms(t));
        let s = gps.slot.take().expect("sample without a fix");
        assert_eq!(s.fix, 0);
    }
}

// ---------------------------------------------------------------- Radio
#[test]
fn radio_decodes_rc_and_rejects_ignore_values() {
    let mut uart = FakeUart::new();
    let cfg = RadioConfig::default();
    let mut radio = Radio::new();
    radio.configure(&cfg);
    radio.begin(&mut uart, ms(0));
    let mut frame = [0u8; mavlink::MAX_FRAME];
    let w = mavlink::rc_channels_override(1, 1, [1500, 1600, 1100, 1400, 1900, 1000, 0, 65535]);
    let n = mavlink::encode(
        0,
        255,
        0,
        mavlink::id::RC_CHANNELS_OVERRIDE,
        w.as_slice(),
        &mut frame,
    );
    uart.feed(&frame[..n]);
    let mut budget = 0;
    while radio.poll(&mut uart, ms(10), &mut budget).is_some() {}
    let rc = radio.slot.take().expect("rc");
    assert_eq!((rc.ch[1], rc.ch[4], rc.ch[6]), (1600, 1900, 1000));
    let w = mavlink::rc_channels_override(1, 1, [0; 8]);
    let n = mavlink::encode(
        1,
        255,
        0,
        mavlink::id::RC_CHANNELS_OVERRIDE,
        w.as_slice(),
        &mut frame,
    );
    uart.feed(&frame[..n]);
    let mut budget = 0;
    while radio.poll(&mut uart, ms(20), &mut budget).is_some() {}
    assert!(radio.slot.take().is_none());
}

#[test]
fn radio_send_drops_instead_of_blocking() {
    let mut uart = FakeUart::new();
    let mut radio = Radio::new();
    let hb = mavlink::heartbeat(0, 1, 0, 0, 0);
    assert!(radio.send(&mut uart, mavlink::id::HEARTBEAT, hb.as_slice()));
    uart.space = 3;
    assert!(!radio.send(&mut uart, mavlink::id::HEARTBEAT, hb.as_slice()));
    assert_eq!(radio.stats(ms(0)).tx_drops, 1);
}

// ---------------------------------------------------------------- BNO085 / SHTP
fn rotation_report(w: f32, x: f32, y: f32, z: f32) -> Vec<u8> {
    let q = |v: f32| ((v * 16384.0) as i16).to_le_bytes();
    let mut r = vec![shtp::ROTATION_VECTOR, 0, 3, 0];
    for v in [x, y, z, w] {
        r.extend_from_slice(&q(v));
    }
    r.extend_from_slice(&[0, 0]); // accuracy estimate
    r
}

#[test]
fn shtp_reports_decode() {
    let mut payload = vec![0xFB, 0, 0, 0, 0]; // base timestamp
    payload.extend([shtp::GYROSCOPE_CALIBRATED, 0, 0, 0]);
    payload.extend((256i16).to_le_bytes()); // 0.5 rad/s in Q9
    payload.extend((0i16).to_le_bytes());
    payload.extend((-512i16).to_le_bytes());
    payload.extend(rotation_report(1.0, 0.0, 0.0, 0.0));
    let reports: Vec<_> = shtp::Reports::new(&payload).collect();
    assert_eq!(reports.len(), 2);
    assert_eq!(
        reports[0],
        shtp::Report::Gyro {
            x: 0.5,
            y: 0.0,
            z: -1.0
        }
    );
    match reports[1] {
        shtp::Report::Rotation { w, status, .. } => {
            assert!((w - 1.0).abs() < 1e-3 || (w + 1.0).abs() < 1e-3);
            assert_eq!(status, 3);
        }
        _ => panic!(),
    }
    assert_eq!(shtp::parse_header(&[0x15, 0x80, 3, 7]), (0x15, true, 3));
    let f = shtp::set_feature(shtp::ROTATION_VECTOR, 10_000);
    assert_eq!(&f[..2], &[0xFD, 0x05]);
    assert_eq!(&f[5..9], &10_000u32.to_le_bytes());
}

/// Simulated BNO085: accepts commands, then serves one report packet per read.
#[test]
fn bno085_driver_resets_configures_and_publishes() {
    #[derive(Default)]
    struct Chip {
        writes: Vec<Vec<u8>>,
        pending: Vec<u8>,
    }
    let chip = Rc::new(RefCell::new(Chip::default()));
    let c2 = chip.clone();
    let mut bus = FakeI2c::new(move |addr, w, r| {
        if addr != 0x4A {
            return false;
        }
        let mut c = c2.borrow_mut();
        if !w.is_empty() {
            c.writes.push(w.to_vec());
            return true;
        }
        if c.pending.is_empty() {
            r.fill(0); // header with length 0: nothing waiting
            return true;
        }
        let n = r.len().min(c.pending.len());
        r[..n].copy_from_slice(&c.pending[..n]);
        if r.len() > 4 {
            c.pending.clear(); // full packet read
        }
        true
    });
    let cfg = Bno085Config::default();
    let mut imu = Bno085::new();
    imu.configure(&cfg);
    imu.begin(ms(0));
    for t in 0..400 {
        imu.poll(&mut bus, ms(t));
    }
    {
        let c = chip.borrow();
        assert_eq!(c.writes[0], vec![5, 0, 1, 0, 1]); // soft reset on channel 1
        let features: Vec<u8> = c
            .writes
            .iter()
            .filter(|w| w.len() == 21 && w[2] == 2)
            .map(|w| w[5])
            .collect();
        assert_eq!(
            features,
            vec![shtp::ROTATION_VECTOR, shtp::GYROSCOPE_CALIBRATED]
        );
    }
    let h = (0.5f32).sqrt();
    let mut packet = rotation_report(h, 0.0, 0.0, h);
    let len = (packet.len() + 4) as u16;
    let mut full = shtp::header(len, shtp::CHANNEL_REPORTS, 0).to_vec();
    full.append(&mut packet);
    chip.borrow_mut().pending = full;
    let next = imu.poll(&mut bus, ms(400)); // checks every interval/4 = 2.5 ms
    imu.poll(&mut bus, next);
    let s = imu.slot.take().expect("imu sample");
    assert!((s.qw - h).abs() < 1e-3 && (s.qz - h).abs() < 1e-3);
    assert!(imu.health().ok());
}

// ---------------------------------------------------------------- I2C manager
thread_local! {
    static CLOCK_US: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}
fn fake_clock() -> Instant {
    CLOCK_US.with(|c| Instant::from_us(c.get()))
}
fn advance_to(t: Instant) {
    CLOCK_US.with(|c| c.set(c.get().max(t.as_us())));
}

/// Baro (0x77) and airspeed (0x28) on one bus, run by the manager the way the
/// sensors task does it: run(), sleep until the returned time, repeat.
#[test]
fn i2c_manager_schedules_devices_and_counts_per_device() {
    use autopilot::drivers::i2c::{Device, I2cManager};
    let chip = Rc::new(RefCell::new(FakeBaro::new()));
    let c2 = chip.clone();
    let bus = FakeI2c::new(move |a, w, r| match a {
        0x77 => c2.borrow_mut().handle(a, w, r),
        0x28 => {
            if r.len() == 4 {
                r.copy_from_slice(&encode4525(8192, 1000, 0));
            }
            true
        }
        _ => false,
    });
    let mut baro = Ms5611::new();
    let mut air = Ms4525do::new();
    baro.configure(&Ms5611Config::default());
    air.configure(&Ms4525Config::default());
    let mut i2c: I2cManager<_, 2> = I2cManager::new(bus, fake_clock);
    let (mut baro_samples, mut air_samples, mut runs) = (0, 0, 0);
    {
        let mut devices: [Device<'_, _>; 2] = [&mut baro, &mut air];
        I2cManager::check(&devices).unwrap();
        i2c.begin(&mut devices);
    }
    while fake_clock() < ms(1000) {
        let next = {
            let mut devices: [Device<'_, _>; 2] = [&mut baro, &mut air];
            i2c.run(&mut devices)
        };
        runs += 1;
        baro_samples += baro.slot.take().is_some() as u32;
        air_samples += air.slot.take().is_some() as u32;
        advance_to(next.max(fake_clock() + autopilot::core::Duration::from_us(100)));
    }
    // OSR 4096: ~9 ms per conversion -> ~100 pressure samples in 1 s (minus temperature
    // conversions); airspeed every 20 ms -> 50, minus the 50 zeroing samples at startup.
    assert!((80..=110).contains(&baro_samples), "{baro_samples}");
    assert_eq!(
        air_samples, 0,
        "airspeed still zeroing during the first 50 samples"
    );
    assert!(
        runs < 600,
        "the task sleeps between deadlines instead of spinning: {runs}"
    );
    let s = i2c.stats();
    assert!(s[0].transactions > 2 * s[1].transactions / 2 && s[1].transactions >= 49);
    assert_eq!((s[0].errors, s[1].errors), (0, 0));
    assert!(baro.health().ok());

    // Unplug the baro: its errors are charged to it, not to the airspeed sensor.
    chip.borrow_mut().alive = false;
    while fake_clock() < ms(1500) {
        let next = {
            let mut devices: [Device<'_, _>; 2] = [&mut baro, &mut air];
            i2c.run(&mut devices)
        };
        advance_to(next.max(fake_clock() + autopilot::core::Duration::from_us(100)));
    }
    let s = i2c.stats();
    assert!(s[0].errors > 0 && s[1].errors == 0);
    assert!(air.slot.take().is_some(), "airspeed keeps working");

    let mut devices: [Device<'_, _>; 2] = [&mut baro, &mut air];
    assert!(i2c.restart(&mut devices, "airspeed"));
    assert!(!i2c.restart(&mut devices, "nope"));
    let mut log = CaptureLog::default();
    i2c.report(&devices, &mut log);
    assert!(log.contains(",baro,119,"), "{}", log.0);
    assert_eq!(i2c.scan().as_slice(), &[0x28]);
}

#[test]
fn i2c_manager_rejects_two_devices_on_one_address() {
    use autopilot::drivers::i2c::{Device, I2cManager};
    let mut a = Ms5611::new();
    let mut b = Ms5611::new();
    let devices: [Device<'_, FakeI2c<fn(u8, &[u8], &mut [u8]) -> bool>>; 2] = [&mut a, &mut b];
    let clash = I2cManager::<_, 2>::check(&devices).unwrap_err();
    assert_eq!(
        (clash.first, clash.second, clash.address),
        ("baro", "baro", 0x77)
    );
}
