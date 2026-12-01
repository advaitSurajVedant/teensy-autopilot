# Raven autopilot V0: Rust / RTIC

Flight software for the V0 avionics board (Teensy 4.1), in Rust. The C++/FreeRTOS branch
(`cpp-freertos/v1`) is the primary one for V0; this branch has the same layout, parameter
names, log format and bench tools, so either firmware can be checked with the same reports.

## Hardware (from the V0 overview deck)

| Device | Part | Bus | Teensy pins |
|---|---|---|---|
| AHRS | BNO085 | I2C 0x4A | 18 SDA, 19 SCL |
| Barometer | MS5611 (GY-63) | I2C 0x77 | 18, 19 |
| Airspeed | MS4525DO + pitot | I2C 0x28 | 18, 19 |
| Rangefinder | VL53L1X | I2C 0x29 + XSHUT | 18, 19, 32 |
| GPS | Adafruit Mini GPS PA1010D | Serial2, NMEA | 7 RX, 8 TX |
| ELRS receiver | RadioMaster XR1 Nano | Serial1, MAVLink 460800 | 0 RX, 1 TX |
| Logging | microSD | built-in SDIO | 42-47 |
| Actuators | 12 PWM channels | | 2 3 4 5 6 15 22 23 28 29 36 37 |

Wiring is in exactly one file: `firmware/src/board.rs`.

## Quick start

```sh
# once: rustup (https://rustup.rs) and
pip install platformio pyserial matplotlib
pio run -e flight -t upload             # the autopilot (cargo builds, PlatformIO uploads)
python tools/test.py                    # every part's tests on your PC (no board)
python tools/test.py ms5611 --board     # one part's tests on the Teensy, with the real sensor
python tools/bench.py run baro          # full bring-up: upload, record, change config, check, report
```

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
  src/drivers/            one folder per peripheral + i2c/ (the I2C bus manager)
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
  src/platform/           I2C, UART, USB serial, servo PWM, SD card, µs clock
  build.rs                memory layout per firmware
scripts/                  PlatformIO -> cargo glue
tools/                    test.py (run any part's tests), bench.py (bring-up + reports), sim_pty.py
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

More: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md). Why C++ is the primary branch for V0:
`docs/RUST_VS_CPP.md` on the `cpp-freertos/v1` branch.

## Status

All ten Teensy firmware environments build. 111 tests pass on the Windows PC,
and 85 logic cases pass unchanged on the Teensy. Hardware clock and PWM tests
pass; the barometer and GPS pass their selftests and full benches. USB startup/reboot, I2C
recovery, and bounded sensor/SD startup have been exercised on the board.

Bring-up is incomplete: BNO085 I2C transfers still lose arbitration, VL53L1X does
not acknowledge. GPS is verified on Serial2 (GPS TX -> pin 7, RX -> pin 8).
Airspeed and radio are not connected. Flight stays in preflight with the motor
output at 1000 us and surfaces at 1500 us. See `AGENT_LOG.md` for measured results,
report locations and the remaining hardware checks. This is not flight-ready.
The Stabilize controller's gains are placeholders; tune them on the bench before flying.

Known gaps vs the C++ branch: no PWM loopback measurement in `bench_pwm` (the selftest's
`platform/servo_pwm` test measures pulses from inside the chip instead), SD runs over
bit-banged SPI (slower than the C++ SDIO driver), no `tasks` stack report.

Contributor change map and restructuring plan: [docs/EXTENDING_THE_AUTOPILOT.md](docs/EXTENDING_THE_AUTOPILOT.md).
XR1 / MS4525DO interface and test guide: [docs/RADIO_AIRSPEED_BRINGUP.md](docs/RADIO_AIRSPEED_BRINGUP.md).
