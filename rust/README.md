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

## Where things are

```
autopilot/                no_std library, no hardware in it (also runs in `cargo test`)
  src/core/               time, health, params (impl_params!), log lines
  src/drivers/            one module per peripheral; drivers take embedded-hal I2C / a ByteStream
  src/messages/           data passed between modules (samples, vehicle state)
  src/state_machine/      table-driven state machine; flight_rules.rs holds the rules
  src/algorithms/         estimator, controllers (manual / stabilize / failsafe), PID, mixer
  src/services/           console, MAVLink telemetry, health reports
  src/flight_core.rs      the whole control pipeline, no RTOS
  tests/                  host tests (drivers with fake buses, logic, MAVLink vs C library)
  examples/               sim_bench_baro: bench firmware simulated on the PC
firmware/                 Teensy-only code
  src/board.rs            the wiring
  src/platform/           I2C, UART, USB serial, servo PWM, SD card, clock
  src/bin/flight.rs       the autopilot: RTIC tasks
  src/flight/             its settings, device table, log routing, console commands
  src/bin/bench.rs        the single-peripheral bring-up firmware
  src/bench/              one block per peripheral (picked with --features bench-<dev>)
scripts/                  PlatformIO -> cargo glue
tools/                    bench.py (bring-up + reports), sim_pty.py
```

## Common changes

| To change... | Edit |
|---|---|
| a pin | `firmware/src/board.rs` |
| a setting (rates, gains, channel mapping) | nothing: `set <name> <value>` on the USB console or from a ground station, then `save` (PARAMS.TXT on the SD card) |
| a default setting | the module's `Config` struct (e.g. `Ms5611Config` in `autopilot/src/drivers/ms5611.rs`) |
| when the vehicle arms / fails safe | `autopilot/src/state_machine/flight_rules.rs` (one row per transition) |
| which surface a channel drives | `outN.func` parameters (aileron, elevator, throttle, rudder, elevons, V-tail, RC passthrough) |
| the control law | add a `Controller` in `autopilot/src/algorithms/`, point a state at it in `flight_rules.rs` |
| the estimator | implement `Estimator` (`autopilot/src/algorithms/estimator.rs`), swap it in `autopilot/src/flight_core.rs` |
| add a peripheral | [docs/ADDING_A_PERIPHERAL.md](docs/ADDING_A_PERIPHERAL.md) |

More: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md). Why C++ is the primary branch for V0:
`docs/RUST_VS_CPP.md` on the `cpp-freertos/v1` branch.

## Status

Builds for the Teensy 4.1 (flight + all 8 bench firmwares, `thumbv7em-none-eabihf`) and
passes the host tests (`cargo test -p autopilot`, 34 tests, including MAVLink frames
checked byte for byte against the official C library). The bench tool passes end to end
against the simulated baro. **It has not run on hardware yet.** The hardware layer
(`firmware/src/platform/`) is the least proven part: bring each peripheral up with
`tools/bench.py` before trusting the flight firmware. The Stabilize controller's gains
are placeholders; tune them on the bench before flying.

Known gaps vs the C++ branch: no PWM loopback measurement in `bench_pwm`, SD runs over
bit-banged SPI (slower than the C++ SDIO driver), no `tasks` stack report.
