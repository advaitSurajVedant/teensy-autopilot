# Raven autopilot V0: C++ / FreeRTOS

Flight software for the V0 avionics board (Teensy 4.1). This is the first version, kept as a reference.
The [Rust version](../rust/) is the one in use. It has the same layout, log format and bench tools.

## Hardware

Schematic and every connection: [../docs/WIRING.md](../docs/WIRING.md).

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

Wiring is in exactly one file: `src/config/board_pins.h`.

## Quick start

```sh
pip install platformio pyserial matplotlib
pio run -e flight -t upload             # the autopilot
python tools/bench.py list              # bring-up tests, one peripheral at a time
python tools/bench.py run baro          # upload, record, change config, check, report
python tools/host_tests.py              # unit tests on your PC (no board)
```

Bring each peripheral up on its own first (only that sensor plugged in), then run
`python tools/bench.py run system`. See [docs/BENCH_TESTING.md](docs/BENCH_TESTING.md).

## Where things are

```
src/config/         board_pins.h: the wiring
src/core/           time, health, params, log lines (no hardware)
src/drivers/        one folder per peripheral; all share drivers/device.h
src/platform/       Teensy wrappers for Wire / Serial used by our drivers
src/messages/       data passed between modules (samples, vehicle state)
src/state_machine/  table-driven state machine; flight_rules.cpp holds the rules
src/algorithms/     estimator, controllers (manual / stabilize / failsafe), PID, mixer
src/services/       console, logging to SD, MAVLink telemetry, health reports
src/app/            flight_core (whole pipeline, no RTOS) + flight_main (FreeRTOS tasks)
src/bench/          the single-peripheral bring-up firmware
test/               host unit tests + a simulated bench_baro
tools/              bench.py (bring-up + reports), host_tests.py
```

## Common changes

| To change... | Edit |
|---|---|
| a pin | `src/config/board_pins.h` |
| a setting (rates, gains, channel mapping) | nothing: `set <name> <value>` on the USB console or from a ground station, then `save` (PARAMS.TXT on the SD card) |
| a default setting | the module's `Config` struct (e.g. `Ms5611Config` in `drivers/ms5611/ms5611.h`) |
| when the vehicle arms / fails safe | `src/state_machine/flight_rules.cpp` (one row per transition) |
| which surface a channel drives | `outN.func` parameters (aileron, elevator, throttle, rudder, elevons, V-tail, RC passthrough) |
| the control law | add a `Controller` in `src/algorithms/`, point a state at it in `flight_rules.cpp` |
| the estimator | implement `Estimator` (`src/algorithms/estimator.h`), swap it in `src/app/flight_core.h` |
| add a peripheral | [docs/ADDING_A_PERIPHERAL.md](docs/ADDING_A_PERIPHERAL.md) |

More: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md), and
[docs/RUST_VS_CPP.md](docs/RUST_VS_CPP.md) for how the two versions compare.

## Status

Compiles for the Teensy 4.1 (flight and all 8 bench firmwares) and passes the host unit tests
(`tools/host_tests.py`, 35 tests, run with sanitizers).

The sensor drivers have run on the hardware: the IMU and airspeed benches pass, and all the sensors read live in
the test bench firmware ([details](docs/SENSOR_CONFIGURATIONS.md#measured-on-the-hardware)). **The flight
firmware itself hasn't been run on the board.** The Stabilize controller's gains are placeholders.
