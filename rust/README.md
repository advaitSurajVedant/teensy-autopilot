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
| GPS | Adafruit Mini GPS PA1010D | Serial1, NMEA | 0 RX, 1 TX |
| ELRS receiver | RadioMaster XR1 Nano | Serial2, MAVLink 460800 | 7 RX, 8 TX |
| Logging | microSD | built-in SDIO | 42-47 |
| Actuators | 12 PWM channels | | 2 3 4 5 6 15 22 23 28 29 36 37 |

Wiring is in exactly one file: `firmware/src/board.rs`.

## Quick start

```sh
# once: rustup (https://rustup.rs) and
pip install platformio pyserial matplotlib
pio run -e flight -t upload             # the autopilot (cargo builds, PlatformIO uploads)
python tools/bench.py list              # bring-up tests, one peripheral at a time
python tools/bench.py run baro          # upload, record, change config, check, report
cargo test -p autopilot                 # unit tests on your PC (no board)
```

Bring each peripheral up on its own first (only that sensor plugged in), then run
`python tools/bench.py run system`. See [docs/BENCH_TESTING.md](docs/BENCH_TESTING.md).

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

```
autopilot/                no_std library, no hardware in it (also runs in `cargo test`)
  src/app/                the autopilot cycle (autopilot.rs), its config and inputs/outputs
  src/estimation/         Estimator trait + the V0 AHRS estimator
  src/modes/              flight states: events.rs, machine.rs, rules.rs (THE rule table)
  src/control/            Control trait; layered.rs (law + mixer), laws/, mixer.rs, pid.rs, sticks.rs
  src/outputs.rs          actuator demands -> pulse widths (servo calibration)
  src/drivers/            one module per peripheral + i2c.rs (the I2C bus manager)
  src/services/           console, MAVLink telemetry, health reports
  src/messages/           data passed between modules (samples, vehicle state)
  src/core/               time (Instant/Duration, µs), health, params, log lines
  tests/                  host tests (drivers with fake buses, I2C manager, pipeline, MAVLink vs C)
  examples/               sim_bench_baro: bench firmware simulated on the PC
firmware/                 Teensy-only code
  src/bin/flight.rs       THE PROGRAM: task table + shared data (start reading here)
  src/flight/tasks/       one file per task; control.rs is the main loop
  src/flight/             settings, devices, logging, console commands, shared-data helpers
  src/bin/bench.rs        the single-peripheral bring-up firmware
  src/bench/targets/      one file per peripheral (picked with --features bench-<dev>)
  src/board.rs            the wiring
  src/platform/           I2C, UART, USB serial, servo PWM, SD card, µs clock
scripts/                  PlatformIO -> cargo glue
tools/                    bench.py (bring-up + reports + live graphs), sim_pty.py
```

## Common changes

| To change... | Edit |
|---|---|
| a pin | `firmware/src/board.rs` |
| a setting (rates, gains, channel mapping) | nothing: `set <name> <value>` on the USB console or from a ground station, then `save` (PARAMS.TXT on the SD card) |
| a default setting | the module's `Config` struct (e.g. `Ms5611Config` in `autopilot/src/drivers/ms5611.rs`) |
| when the vehicle arms / fails safe | `autopilot/src/modes/rules.rs` (one row per transition) |
| which surface a channel drives | `outN.func` parameters (aileron, elevator, throttle, rudder, elevons, V-tail, RC passthrough) |
| servo travel / reverse / disarmed value | `outN.min/trim/max/rev/disarm` parameters |
| a control law | `autopilot/src/control/laws/` (+ a `ControlMode` and a state pointing at it in `rules.rs`) |
| the whole control (e.g. one combined algorithm) | implement `Control`, change `FlightControl` in `autopilot/src/app/autopilot.rs` |
| the estimator | implement `Estimator`, change `FlightEstimator` in `autopilot/src/app/autopilot.rs` |
| a task's rate or priority | `firmware/src/bin/flight.rs` (priority) and the task's file (rate) |
| add a peripheral | [docs/ADDING_A_PERIPHERAL.md](docs/ADDING_A_PERIPHERAL.md) |

More: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md). Why C++ is the primary branch for V0:
`docs/RUST_VS_CPP.md` on the `cpp-freertos/v1` branch.

## Status

Builds for the Teensy 4.1 (flight + all 8 bench firmwares, `thumbv7em-none-eabihf`) and
passes the host tests (`cargo test -p autopilot`, 40 tests, including MAVLink frames
checked byte for byte against the official C library). The bench tool passes end to end
against the simulated baro. **It has not run on hardware yet.** The hardware layer
(`firmware/src/platform/`) is the least proven part: bring each peripheral up with
`tools/bench.py` before trusting the flight firmware. The Stabilize controller's gains
are placeholders; tune them on the bench before flying.

Known gaps vs the C++ branch: no PWM loopback measurement in `bench_pwm`, SD runs over
bit-banged SPI (slower than the C++ SDIO driver), no `tasks` stack report.
