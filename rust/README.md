# Raven autopilot V0: Rust

The version in use. It runs on [RTIC](https://rtic.rs) on a Teensy 4.1. The hardware and wiring are in
[docs/WIRING.md](../docs/WIRING.md). What works and what hasn't been tested is in [docs/HANDOFF.md](../docs/HANDOFF.md).

## Setup

1. Install [Git](https://git-scm.com), [Python 3.10 or newer](https://www.python.org) and [rustup](https://rustup.rs),
   then open a new terminal.
   - **Windows:** let rustup install the Visual Studio build tools if it offers to.
   - **Ubuntu and Debian:** run `sudo apt install git curl build-essential python3-venv python3-tk` before rustup, and
     install PJRC's [udev rules](https://www.pjrc.com/teensy/00-teensy.rules), or uploads are refused.
2. In this folder (`rust/`):

   Windows
   ```bat
   python -m venv .venv
   .venv\Scripts\pip install platformio pyserial matplotlib
   .venv\Scripts\python tools\test.py
   ```
   macOS and Linux
   ```sh
   python3 -m venv .venv
   .venv/bin/pip install platformio pyserial matplotlib
   .venv/bin/python tools/test.py
   ```
   The last line runs the unit tests, which need no board. The first run downloads the right Rust compiler.

Everything else in this README uses plain `python` and `pio`. Run `.venv\Scripts\activate` (or
`source .venv/bin/activate`) once per terminal to make those work. If PowerShell refuses it, type `cmd` first.

## The dashboard

Double-click `tools\test_bench.bat`, or run `python tools/test_bench.py`. It shows every sensor, the radio and the SD
card live, and has two upload buttons:

| Button | What goes on the Teensy | Link mode of the Pocket |
|---|---|---|
| **Upload Rust flight** | this flight firmware | MAVLink |
| **Upload firmware** | a C++ test program ([test_bench](tools/hw_tests/README.md)) that never drives the servo outputs. It can also send sticks from the keyboard through a second XR1, send messages over the radio, and browse the SD card. | Normal (CRSF) |

- If an upload keeps waiting, press the button on the Teensy.
- **Leave the servo pins empty.** The flight firmware sends pulses on outputs 1 to 4 as soon as it boots, and
  [they haven't been tested](../docs/CONTROL.md#servo-outputs).
- Only one program can use the Teensy's serial port, so close the dashboard before running anything below.

## Command line

```sh
pio run -e flight -t upload             # build and upload the flight firmware
python tools/test.py                    # all unit tests on the PC
python tools/test.py ms5611             # one part's tests
python tools/test.py ms5611 --board     # the same tests on the Teensy, plus the real sensor
python tools/bench.py run baro          # a longer guided test with graphs and a report
```

More: [docs/TESTING.md](docs/TESTING.md) and [bench testing](../docs/BENCH_TESTING.md).

## Radio link mode

This firmware reads MAVLink from the receiver. The C++ test program reads CRSF. Both the Pocket and the receiver have
to be switched, in the ExpressLRS script on the Pocket (SYS > Tools > ExpressLRS):

- **To MAVLink:** with the receiver powered and linked ("C" at the top right), set **Other Devices > (your receiver) >
  serial protocol > MAVLink**. Unplug the receiver, set **Link Mode > MAVLink**, plug it back in and wait for the "C".
- **Back to CRSF:** set **Link Mode > Normal**, then the receiver's serial protocol to CRSF.

Both need ExpressLRS 3.5 or newer ([more](https://www.expresslrs.org/software/mavlink/)). The receiver's "Target SysID"
has to match `radio.sysid`, which is 1.

## Where things are

```
autopilot/src/       everything that decides something. No hardware in it, so the tests run on a PC.
  app/               one control cycle: Autopilot::step()
  estimation/        sensor samples to attitude, altitude, airspeed
  modes/             arming, flight states and failsafe. rules.rs is the whole rule table.
  control/           control laws, PID, mixer, sticks
  outputs/           servo travel, reverse and disarmed values
  drivers/           one folder per device
  services/          console, telemetry, health reports
  core/ messages/    time, parameters, log lines, and the data passed between parts
  testkit/           helpers for the tests
firmware/src/        everything that touches the Teensy
  bin/flight.rs      the flight firmware: which tasks run and what they share. Start reading here.
  flight/tasks/      one file per task. control.rs is the main loop.
  board.rs           the pins
  platform/          I2C, UART, USB, servo pulses, SD card, clock
  bin/bench.rs       runs one device at a time
  bin/selftest.rs    runs the tests on the Teensy
tools/               the dashboard, the test runner, the bench tool, and small C++ sketches (hw_tests/)
```

Every part is a folder with the code in `mod.rs` and its tests in `tests.rs`. `python tools/test.py list` lists them.

## Changing something

| To change | Edit |
|---|---|
| a setting | nothing. `set <name> <value>` in the dashboard's Console tab, then `save`. [All of them](../docs/PARAMETERS.md). |
| a default | the part's `Config` at the top of its `mod.rs` |
| a pin | `firmware/src/board.rs` |
| when it arms or fails safe | `autopilot/src/modes/rules.rs`, one row per transition |
| how a mode flies | `autopilot/src/control/laws/` |
| an airframe type (elevons, V-tail) | `outN.func`, or `autopilot/src/control/mixer/` for a new one |
| the estimator, or the whole control | write a new `Estimator` or `Control`, and change `FlightEstimator` or `FlightControl` in `autopilot/src/app/autopilot.rs` |
| how often a task runs | its file in `firmware/src/flight/tasks/`. Its priority is in `bin/flight.rs`. |
| add a sensor | [docs/ADDING_A_PERIPHERAL.md](docs/ADDING_A_PERIPHERAL.md) |

Then run `python tools/test.py`. How it all fits together: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).
