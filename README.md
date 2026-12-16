# Raven autopilot V0 for the Teensy 4.1

Flight software for a small fixed-wing avionics board built around a Teensy 4.1. It reads the sensors, takes the
pilot's sticks over a radio link, runs a 100 Hz control loop, sends servo pulses, and logs everything to USB and an SD
card.

## Status

| Part | State |
|---|---|
| Sensors, radio receiver, SD logging, 100 Hz loop | Work together on a breadboard, disarmed |
| **Servo and ESC outputs** | **Not tested.** No servo, ESC or scope has ever been connected. |
| **Arming, modes, failsafe** | Pass the unit tests. **Never tried on the board.** |
| **Control gains** | **Placeholders** |
| **Flight** | **Never flown** |

[docs/HANDOFF.md](docs/HANDOFF.md) has the details, what's left to do and the known problems.

## Hardware

[![Breadboard schematic](docs/wiring.svg)](docs/WIRING.md)

| Part | What it's for | Connection |
|---|---|---|
| BNO085 | attitude and heading | I2C, pins 18 and 19 |
| MS5611 | altitude | I2C |
| MS4525DO | airspeed | I2C |
| VL53L1X | height above ground | I2C, and reset on pin 32 |
| PA1010D | GPS | Serial2, pins 7 and 8 |
| RadioMaster XR1 Nano | sticks from a RadioMaster Pocket, and telemetry back | Serial1, pins 0 and 1 |
| microSD | logs and saved settings | the Teensy's own slot |

Every connection is in [docs/WIRING.md](docs/WIRING.md).

## Quick start

1. Install [Git](https://git-scm.com), [Python 3.10 or newer](https://www.python.org) and [rustup](https://rustup.rs),
   then open a new terminal.
   - **Windows:** let rustup install the Visual Studio build tools if it offers to.
   - **Ubuntu and Debian:** run `sudo apt install git curl build-essential python3-venv python3-tk` before rustup, and
     install PJRC's [udev rules](https://www.pjrc.com/teensy/00-teensy.rules), or uploads are refused.
2. Get the code and run the tests. They need no board.

   Windows
   ```bat
   git clone https://github.com/advaitSurajVedant/teensy-autopilot
   cd teensy-autopilot\rust
   python -m venv .venv
   .venv\Scripts\pip install platformio pyserial matplotlib
   .venv\Scripts\python tools\test.py
   ```
   macOS and Linux
   ```sh
   git clone https://github.com/advaitSurajVedant/teensy-autopilot
   cd teensy-autopilot/rust
   python3 -m venv .venv
   .venv/bin/pip install platformio pyserial matplotlib
   .venv/bin/python tools/test.py
   ```
3. Plug the Teensy in, with **nothing on the servo pins**, and open the dashboard: double-click
   `tools\test_bench.bat`, or run `.venv/bin/python tools/test_bench.py`.
4. Press **Upload Rust flight**. The first build takes a few minutes. Every sensor, the radio and the SD card then show
   up live. If the upload keeps waiting, press the button on the Teensy.

## What's in here

| Folder | What's in it |
|---|---|
| [`rust/`](rust/README.md) | The version in use, the dashboard and the bench tools |
| [`cpp/`](cpp/README.md) | The first version, kept as a reference. Its sensor drivers have run on the board, its flight firmware hasn't. |
| [`docs/`](docs/) | Pages that apply to both |

| Page | What's in it |
|---|---|
| [HANDOFF](docs/HANDOFF.md) | what works, what's left, known problems |
| [WIRING](docs/WIRING.md) | the schematic, every connection, and how to check it |
| [CONTROL](docs/CONTROL.md) | the control loop, arming, modes, failsafe, servo outputs |
| [PARAMETERS](docs/PARAMETERS.md) | every setting |
| [LOG_FORMAT](docs/LOG_FORMAT.md) | every line in the USB and SD logs |
| [DRIVERS](docs/DRIVERS.md) | each sensor, the radio and the SD card |
| [BENCH_TESTING](docs/BENCH_TESTING.md) | testing one device at a time, and what has been measured |
| [rust/docs/](rust/docs/) | how the code fits together, adding a sensor, testing |

Every pull request runs the unit tests of both versions, builds all the firmware, and follows the quick start on Windows, macOS
and Linux ([ci.yml](.github/workflows/ci.yml)).
