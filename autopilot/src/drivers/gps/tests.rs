//! Tests for the GPS driver and NMEA parser. PC: `python tools/test.py gps`.
//! Teensy (logic + real module): `python tools/test.py gps --board`.
//! Full bring-up with a report: `python tools/bench.py run gps`.
use super::*;
use crate::testkit::prelude::*;

crate::cases!("drivers/gps":
    nmea_parses_and_checks,
    epochs_and_baud_switching,
    restart_changes_baud_using_the_current_link,
    without_satellites_still_publishes,
    board_test_passes_on_a_fake_module;
    on_board: module_sends_nmea,
);

const GGA: &str = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
const RMC: &str = "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n";

fn restart_changes_baud_using_the_current_link() -> TestResult {
    let mut uart = FakeUart::new();
    let mut gps = Gps::new();
    gps.configure(&GpsConfig { baud_target: 57600, ..Default::default() });
    gps.begin(&mut uart, ms(0));
    gps.poll(&mut uart, ms(200));
    ensure_eq!(uart.baud, 57600);
    gps.configure(&GpsConfig::default());
    gps.begin(&mut uart, ms(300));
    ensure_eq!(uart.baud, 57600); // send the change command where the module listens
    ensure!(uart.sent(b"$PMTK251,9600"));
    gps.poll(&mut uart, ms(500));
    ensure_eq!(uart.baud, 9600);
    Ok(())
}

fn nmea_parses_and_checks() -> TestResult {
    let mut p = nmea::NmeaParser::default();
    let mut last = None;
    for b in GGA.bytes().chain(RMC.bytes()) {
        if let Some(s) = p.feed(b) {
            last = Some(s);
        }
    }
    ensure_eq!(last, Some(nmea::Sentence::Rmc));
    let f = p.fix();
    ensure_near!(f.lat_deg, 48.1173, 1e-6);
    ensure_near!(f.lon_deg, 11.516_666_667, 1e-6);
    ensure_eq!(f.satellites, 8);
    ensure_near!(f.speed_mps, 22.4 * 0.514444, 1e-3);
    // One wrong checksum digit: rejected and counted.
    for b in "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48\r\n".bytes() {
        p.feed(b);
    }
    ensure_eq!(p.checksum_errors(), 1);
    ensure_near!(nmea::parse_coordinate("3345.1234", "S"), -(33.0 + 45.1234 / 60.0), 1e-9);
    ensure_eq!(nmea::make_command("PMTK220,200").as_str(), "$PMTK220,200*2C\r\n");
    Ok(())
}

fn epochs_and_baud_switching() -> TestResult {
    let mut uart = FakeUart::new();
    let mut gps = Gps::new();
    gps.configure(&GpsConfig {
        baud_target: 57600,
        ..Default::default()
    });
    gps.begin(&mut uart, ms(0));
    ensure_eq!(uart.baud, 9600);
    ensure!(uart.sent(b"$PMTK251,57600"), "asks the module to switch baud");
    gps.poll(&mut uart, ms(200));
    ensure_eq!(uart.baud, 57600);
    uart.feed(GGA.as_bytes());
    uart.feed(RMC.as_bytes());
    gps.poll(&mut uart, ms(300));
    let s = some!(gps.slot.take());
    ensure_eq!((s.fix, s.satellites), (1, 8));
    gps.poll(&mut uart, ms(310));
    ensure!(gps.slot.take().is_none(), "one sample per epoch");
    gps.poll(&mut uart, ms(3500)); // silent for over 3 s: try the other baud
    ensure_eq!(uart.baud, 9600);
    Ok(())
}

fn without_satellites_still_publishes() -> TestResult {
    // Indoors: RMC arrives with an empty time field. Every one is still a sample.
    let mut uart = FakeUart::new();
    let mut gps = Gps::new();
    gps.configure(&GpsConfig::default());
    gps.begin(&mut uart, ms(0));
    for t in [100, 300] {
        uart.feed(b"$GNRMC,,V,,,,,,,,,,N*4D\r\n");
        gps.poll(&mut uart, ms(t));
        let s = some!(gps.slot.take());
        ensure_eq!(s.fix, 0);
    }
    Ok(())
}

// ---------------------------------------------------------------- on the board

/// The real GPS module talks NMEA on Serial2 and the driver publishes samples.
/// No satellites needed (indoors is fine): this checks the wiring and the baud.
fn module_sends_nmea(board: &mut Board) -> TestResult {
    let mut gps = Gps::new();
    gps.configure(&GpsConfig::default());
    gps.begin(&mut board.gps, (board.now)());
    let mut samples = 0;
    board.poll_for(3000, |b, now| {
        gps.poll(&mut b.gps, now);
        samples += gps.slot.take().is_some() as u32;
        samples >= 1 && gps.parser().sentences() >= 4
    });
    let p = gps.parser();
    ensure!(p.sentences() > 0, "no NMEA: GPS TX -> pin 7, RX -> pin 8, 3.3 V, {} baud?", gps.current_baud());
    ensure!(p.sentences() >= 4, "only {} NMEA sentences in 3 s", p.sentences());
    ensure!(samples >= 1, "{} sentences but no sample (no RMC sentence?)", p.sentences());
    ensure!(p.checksum_errors() <= 1, "{} bad checksums (noise on the line?)", p.checksum_errors());
    Ok(())
}

fn board_test_passes_on_a_fake_module() -> TestResult {
    let mut sim = simulate(|_, _, _| false);
    for _ in 0..4 {
        sim.gps.feed(b"$GNRMC,,V,,,,,,,,,,N*4D\r\n"); // indoors: no time, no fix
    }
    sim.run(module_sends_nmea)
}
