# Raven autopilot V0: Rust / RTIC

Flight software for the V0 avionics board (Teensy 4.1), in Rust. This is the version in use. The
C++/FreeRTOS version ([`../cpp/`](../cpp/)) came first and has the same layout, parameter names, log
format and bench tools, so either firmware can be checked with the same reports.

## Hardware

Schematic, every connection and the power notes: [../docs/WIRING.md](../docs/WIRING.md).

| Device | Part | Bus | Teensy pins |
|---|---|---|---|
| AHRS | BNO085 | I2C 0x4A | 18 SDA, 19 SCL |
| Barometer | MS5611 (GY-63) | I2C 0x77 | 18, 19 |
| Airspeed | MS4525DO + pitot | I2C 0x28 | 18, 19 |
| Rangefinder | VL53L1X | I2C 0x29 + XSHUT | 18, 19, 32 |
| GPS | Adafruit Mini GPS PA1010D | Serial2, NMEA | 7 RX, 8 TX |
| ELRS receiver ("XR1 B") | RadioMaster XR1 Nano | Serial1, MAVLink 460800 (see [Radio link mode](#radio-link-mode)) | 0 RX, 1 TX |
| Logging | microSD in the Teensy's slot | 4-bit SDIO (uSDHC1) | 42-47 |
| Actuators | 12 PWM channels | | 2 3 4 5 6 15 22 23 28 29 36 37 |
| Bench only: "XR1 A" | XR1 Nano flashed RX-as-TX | Serial4, CRSF 400k (C++ test bench keyboard handset) | 16 RX, 17 TX |

The pins are set in exactly one file: `firmware/src/board.rs` (the C++ test bench: `tools/hw_tests/test_bench/src/config/board_pins.h`).

## Setup (once, Windows)

1. Install [Git](https://git-scm.com), [Python 3.12](https://www.python.org) (with tcl/tk, the
   default) and [rustup](https://rustup.rs) (accept the Visual Studio build tools if it offers
   them). The Rust version and the Teensy target (`thumbv7em-none-eabihf`) come from
   `rust-toolchain.toml` and install by themselves on the first build.
2. In this folder (`rust/`):
   ```bat
   python -m venv .venv
   .venv\Scripts\pip install platformio pyserial matplotlib
   ```
   Every `.bat` file below uses `.venv` when it exists (otherwise the `python` on PATH).
   PlatformIO downloads the Teensy platform and loader on the first upload.
3. Plug the Teensy in by USB. Only one program can use its serial port at a time, so close
   the dashboard before running a bench test, and the other way round.

## Quick start

**The test bench dashboard** (every sensor, the radio and the SD card in one window):

```bat
tools\test_bench.bat
```

The top bar has two upload buttons. Each builds, uploads (it retries; if it keeps waiting,
press the Teensy's button) and reconnects by itself:

| Button | Firmware | What the dashboard shows |
|---|---|---|
| **Upload firmware** | C++ test bench (`tools/hw_tests/test_bench`) | Sensors tab; Radio tab with the keyboard handset (XR1 A -> XR1 B), text up/down, ping, or the Pocket through XR1 B; SD tab: list/read/write files, record, 1 MiB speed test. Needs the Pocket in **Normal** link mode (CRSF). |
| **Upload Rust flight** | the flight firmware in this folder (`pio run -e flight`) | Sensors tab and update rates (with working `restart` links); Radio tab with the Pocket's sticks over MAVLink (ch1-8); SD tab: the logger's file, KB written, write times, stop/start/read-back check. Needs the Pocket in **MAVLink** link mode. Drives all 12 outputs (throttle 1000 us while disarmed): nothing on the servo pins, props off. |

Other one-click tools (double-click):

| File | What it does |
|---|---|
| `tools\pocket_monitor.bat` | the Pocket's 12 channels and link quality in a terminal (C++ test bench firmware) |
| `tools\run\sd_logger_test.bat` | Rust SD bench: 1 MiB write/read/verify, raw read speed, logging at 200 and 2000 lines/s, report in `bench_results/sd/` |
| `tools\run\sd_logger_test_spi.bat` | the same test on the old bit-banged SPI driver, for comparison (unplug the Teensy once afterwards) |
| `tools\radio_lab.bat` | old name for the dashboard (opens the same window) |

**Command line** (Rust firmware):

```sh
pio run -e flight -t upload             # the autopilot (cargo builds, PlatformIO uploads)
python tools/test.py                    # every part's tests on your PC (no board)
cargo test -p autopilot                 # the same host tests through cargo
python tools/test.py ms5611 --board     # one part's tests on the Teensy, with the real sensor
python tools/bench.py run baro          # full bring-up: upload, record, change config, check, report
python tools/bench.py list              # every bench test and its wiring
```

### Radio link mode

The Rust radio driver reads **MAVLink** (460800 baud) from XR1 B; the C++ test bench reads
**CRSF**. Which one XR1 B sends is an ExpressLRS setting on the Pocket (SYS > Tools >
ExpressLRS; the Lua script is on the Pocket's SD card):

- To MAVLink: with XR1 B powered and linked ("C" top right), **Other Devices > XR1 B >
  serial protocol > MAVLink**. Then unplug XR1 B (the link mode can't change while
  connected) and set **Link Mode > MAVLink**. Plug it back in and wait for the "C".
- Back to CRSF: Link Mode > Normal, then the receiver's serial protocol > CRSF.

Both ends need ExpressLRS 3.5 or newer (the XR1s run 3.6.4). MAVLink mode fixes the
telemetry ratio at 1:2. Details: <https://www.expresslrs.org/software/mavlink/>.

Every part has its own tests next to its code (`<part>/tests.rs`), run on the PC and on
the Teensy by the same command: [docs/TESTING.md](docs/TESTING.md). Bring each peripheral
up on its own first (only that sensor plugged in), then run `python tools/bench.py run
system`: [docs/BENCH_TESTING.md](docs/BENCH_TESTING.md).

## What runs on the Teensy

`firmware/src/bin/flight.rs` is the program. It has no Arduino-style `loop()`: RTIC runs
six tasks, each its own loop at its own rate, and the file is just their schedule and
the data they share. **The main loop is `firmware/src/flight/tasks/control.rs`**: every
1/`sys.loop_hz` it copies the latest inputs, calls `Autopilot::step()`, writes the servo
pulses and publishes the result. Every decision is in `Autopilot::step()`
(`autopilot/src/app/autopilot.rs`), which only wires the stages together:

```
sensors ─▶ estimation ─▶ vehicle state ──────────┐
RC ─────▶ modes (events + rule table) ─▶ mode ───┤
RC ─────▶ sticks ───────────────────────▶ pilot ─┴▶ control ─▶ actuators ─▶ outputs ─▶ µs pulses
```

`control` is one interface (`Control`): today a control law + a mixer (`Layered`), but a
single combined algorithm plugs into the same place. `outputs` is servo calibration
(min/trim/max/reverse, disarmed values) and stays the same whatever the control is.

## Where things are

Every part is a folder: `mod.rs` (the code, its settings, a top comment saying what it
does) and `tests.rs` (its tests). [docs/PARTS.md](docs/PARTS.md) lists them all.

```
autopilot/                no_std library, no hardware in it (also runs in `cargo test`)
  src/app/                the autopilot cycle (autopilot.rs), its config and inputs/outputs
  src/estimation/ahrs/    the V0 estimator (Estimator trait in estimation/mod.rs)
  src/modes/              flight states: events.rs, machine.rs, rules.rs (THE rule table)
  src/control/            Control trait; layered/ (law + mixer), laws/, mixer/, pid/, sticks/
  src/outputs/            actuator demands -> pulse widths (servo calibration)
  src/drivers/            one folder per peripheral + i2c/ (the I2C bus manager) + sdio/ (SD protocol)
  src/services/           console/, telemetry/, health_report/
  src/messages/           data passed between parts (samples, vehicle state)
  src/core/               time/, health/, params/, log_line/
  src/testkit/            test helpers: ensure! macros, fakes, Board, the on-board runner
  src/lib.rs              the parts index + ALL_TESTS (every part's tests)
  examples/               sim_bench_baro, selftest_host: firmware simulated on the PC
firmware/                 Teensy-only code
  src/bin/flight.rs       THE PROGRAM: task table + shared data (start reading here)
  src/flight/tasks/       one file per task; control.rs is the main loop
  src/flight/             settings, devices, logging, console commands, shared-data helpers
  src/bin/bench.rs        the single-peripheral bring-up firmware
  src/bench/targets/      one file per peripheral (picked with --features bench-<dev>)
  src/bin/selftest.rs     the on-board test firmware (tools/test.py --board)
  src/board.rs            the wiring
  src/platform/           I2C, UART, USB serial, servo PWM, µs clock, SD card:
                          sd.rs (logger), sdio.rs (4-bit SDIO, default), sd_spi.rs (--features sd-spi)
  build.rs                memory layout per firmware
scripts/                  PlatformIO -> cargo glue
tools/                    test.py (run any part's tests), bench.py + bench_plans.py (bring-up + reports), sim_pty.py
  test_bench.py/.bat      the dashboard (C++ test bench or Rust flight firmware)
  pocket_monitor.py/.bat  the Pocket's channels in a terminal
  radio_lab.py/.bat       old name for the dashboard; radio_lab_model.py = handset, radio and sensor-line parsing
  serial_session.py       record a serial port to a file until a pattern
  run/                    one-click bench tests (.bat)
  hw_tests/               PlatformIO C++ sketches: test_bench (the dashboard firmware), radio_lab,
                          sd_check (SDIO + SPI card probe), elrs_loopback, elrs_bridge
```

## Common changes

| To change... | Edit |
|---|---|
| a pin | `firmware/src/board.rs` |
| a setting (rates, gains, channel mapping) | nothing: `set <name> <value>` on the USB console or from a ground station, then `save` (PARAMS.TXT on the SD card) |
| a default setting | the part's `Config` struct (e.g. `Ms5611Config` in `autopilot/src/drivers/ms5611/mod.rs`) |
| when the vehicle arms / fails safe | `autopilot/src/modes/rules.rs` (one row per transition) |
| which surface a channel drives | `outN.func` parameters (aileron, elevator, throttle, rudder, elevons, V-tail, RC passthrough) |
| servo travel / reverse / disarmed value | `outN.min/trim/max/rev/disarm` parameters |
| a control law | `autopilot/src/control/laws/` (+ a `ControlMode` and a state pointing at it in `rules.rs`) |
| the whole control (e.g. one combined algorithm) | implement `Control`, change `FlightControl` in `autopilot/src/app/autopilot.rs` |
| the estimator | implement `Estimator`, change `FlightEstimator` in `autopilot/src/app/autopilot.rs` |
| a task's rate or priority | `firmware/src/bin/flight.rs` (priority) and the task's file (rate) |
| add a peripheral | [docs/ADDING_A_PERIPHERAL.md](docs/ADDING_A_PERIPHERAL.md) |
| anything | then run its tests: `python tools/test.py <part>` (and `--board`) |

Sensor settings and measured configuration coverage: [docs/SENSOR_CONFIGURATIONS.md](docs/SENSOR_CONFIGURATIONS.md).

More: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md). How the two versions compare:
[../cpp/docs/RUST_VS_CPP.md](../cpp/docs/RUST_VS_CPP.md).

## Status (2026-12-06)

On the bench the Rust flight firmware runs with every peripheral reporting healthy: IMU 100 Hz,
barometer ~84 Hz, airspeed 50 Hz, lidar 20 Hz, GPS 5 Hz (a fix outdoors, none indoors),
MAVLink RC from the RadioMaster Pocket through XR1 B
(~190 messages/s), and SD logging over 4-bit SDIO
(`card_mb=503 type=SDSC v2 bus=sdio4 clock_khz=24750 mounted`, ~16 kB/s of log, slowest
write ~60 ms).
`cargo test -p autopilot`: 141 host tests pass (11 of them for the SDIO driver against a
simulated controller and card). Flight stays disarmed with the motor output at 1000 us and
surfaces at 1500 us.

This is not flight-ready. The Stabilize controller's gains are placeholders; tune them on
the bench before flying. What's left to do: [../docs/HANDOFF.md](../docs/HANDOFF.md). Every test
run and result by date: [AGENT_LOG.md](AGENT_LOG.md).

Known gaps:
- SD logging goes through `embedded-sdmmc`, which writes one 512-byte block per command.
  Fast logging (a preallocated file written with multi-block SDIO writes) is next; then
  re-run `tools\run\sd_logger_test.bat` for SDIO speeds.
- The `rc` log stream has channels 1-8 only.
- No PWM loopback measurement in `bench_pwm` (the selftest's `platform/servo_pwm` test
  measures pulses from inside the chip instead), no `tasks` stack report.

Contributor change map and restructuring plan: [docs/EXTENDING_THE_AUTOPILOT.md](docs/EXTENDING_THE_AUTOPILOT.md).
XR1 / MS4525DO interface and test guide: [docs/RADIO_AIRSPEED_BRINGUP.md](docs/RADIO_AIRSPEED_BRINGUP.md).
