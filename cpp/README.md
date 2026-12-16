# Raven autopilot V0: C++

The first version, on FreeRTOS, kept as a reference. **Use the [Rust version](../rust/README.md) for new work.**

Its sensor drivers have run on the board, and the dashboard's test program still uses copies of them. **The flight
firmware here builds and passes its unit tests, but it has never run on the board.** Like in the Rust version, the servo
outputs are untested, the control gains are placeholders, and it has never flown.

Both versions use the same pins, parameters and log lines, so the shared pages apply to this one too:
[wiring](../docs/WIRING.md), [control](../docs/CONTROL.md), [parameters](../docs/PARAMETERS.md),
[log format](../docs/LOG_FORMAT.md), [drivers](../docs/DRIVERS.md) and [bench testing](../docs/BENCH_TESTING.md).

## Setup

Install Git and Python the way the [Rust version](../rust/README.md#setup) says. Then, in this folder (`cpp/`):

Windows
```bat
python -m venv .venv
.venv\Scripts\pip install platformio pyserial matplotlib
.venv\Scripts\activate
```
macOS and Linux
```sh
python3 -m venv .venv
.venv/bin/pip install platformio pyserial matplotlib
source .venv/bin/activate
```

If PowerShell refuses the last line, type `cmd` first.

## Using it

```sh
pio run -e flight                 # build the flight firmware (add -t upload to upload it)
python tools/host_tests.py        # unit tests on the PC. Needs g++ or clang++ (MinGW on Windows).
python tools/bench.py run baro    # test one sensor, with graphs and a report
python tools/dashboard.py         # the older dashboard, with its own test firmware
```

Leave the servo pins empty. The flight firmware sends pulses on outputs 1 to 4 as soon as it boots.

The [dashboard in `rust/tools`](../rust/README.md#the-dashboard) is newer and shows more.

## Where things are

```
src/config/         board_pins.h: the servo pins and XSHUT. The other pins come with the port.
src/app/            flight_core: one control cycle, no RTOS. flight_main.cpp: the FreeRTOS tasks.
src/state_machine/  arming, flight states and failsafe. flight_rules.cpp is the whole rule table.
src/algorithms/     estimator, control laws, PID, mixer
src/drivers/        one folder per device
src/services/       console, SD logging, telemetry, health reports
src/core/           parameters, log lines, time
src/messages/       the data passed between parts
src/platform/       the Teensy's I2C and serial ports
src/bench/          the one-device-at-a-time test firmware, and the dashboard firmware
test/               unit tests
tools/              bench tool, dashboard, unit test runner
```

How it fits together is in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md), and adding a sensor in
[docs/ADDING_A_PERIPHERAL.md](docs/ADDING_A_PERIPHERAL.md).

| To change | Edit |
|---|---|
| a setting | nothing. `set <name> <value>` on the USB console, then `save`. |
| a default | the device's `Config` struct, for example `Ms5611Config` in `src/drivers/ms5611/ms5611.h` |
| when it arms or fails safe | `src/state_machine/flight_rules.cpp`, one row per transition |
| the control law | add a `Controller` in `src/algorithms/` and point a state at it in `flight_rules.cpp` |
| the estimator | implement `Estimator` (`src/algorithms/estimator.h`) and use it in `src/app/flight_core.h` |

Many files in `src/` are copied into `rust/tools/hw_tests/test_bench/src/`. If you change one, change both.

## Unit tests

`tools/host_tests.py` compiles everything that has no hardware in it and runs `test/`. The first run downloads the
MAVLink headers. The BNO085, VL53L1X, SD card and FreeRTOS code isn't covered, because it needs the Arduino libraries.

Add a test with `TEST(name) { CHECK(...); CHECK_NEAR(a, b, tolerance); }` in `test/test_drivers.cpp` or
`test/test_logic.cpp`. `test/fakes.h` has a fake I2C bus, serial port and log.
