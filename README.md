# Raven autopilot V0 for the Teensy 4.1

Flight software for the TeensyPilot V0 board, a fixed-wing avionics board built around a Teensy 4.1. It reads
the sensors, takes the pilot's sticks over a radio link, runs a 100 Hz control loop, drives 12 servo and ESC
outputs and logs everything to USB and an SD card.

**Status:** everything works together on a breadboard. It has not flown, and the stabilize gains are placeholders.

| Start here | |
|---|---|
| [docs/HANDOFF.md](docs/HANDOFF.md) | What works, what's left, and the known problems |
| [docs/WIRING.md](docs/WIRING.md) | The breadboard schematic, every connection, and how to move it to a perfboard |
| [rust/README.md](rust/README.md) | Setup, uploading, the dashboard, and where to change things in the code |

## What's in here

| Folder | What it is | State |
|---|---|---|
| [`rust/`](rust/) | The version in use: Rust on RTIC, plus the dashboard and bench tools. | Runs on the breadboard with every sensor, the radio and SD logging |
| [`cpp/`](cpp/) | The first version: C++ on FreeRTOS, with the same structure. Kept as a reference. | Sensor drivers tested on the hardware. The flight firmware builds but hasn't run on the board |
| [`docs/`](docs/) | Wiring, handoff notes, and reference pages for both versions. | |

Unit tests run on a PC with no board: 141 pass in Rust and 35 in C++.

## Hardware

[![Breadboard schematic](docs/wiring.svg)](docs/WIRING.md)

| Part | What it does | Connection |
|---|---|---|
| BNO085 | attitude and heading | I2C, pins 18 and 19 |
| MS5611 | barometric altitude | I2C |
| MS4525DO | airspeed | I2C |
| VL53L1X | height above ground | I2C, plus reset on pin 32 |
| PA1010D | GPS | Serial2, pins 7 and 8 |
| RadioMaster XR1 Nano | sticks from a RadioMaster Pocket, telemetry back | Serial1, pins 0 and 1 |
| microSD | logs and saved settings | the Teensy's own slot |

Both versions use the same pins, so the same wiring runs either one.

## Quick start

On Windows, install [Git](https://git-scm.com), [Python 3.12](https://www.python.org) and
[rustup](https://rustup.rs) (accept the Visual Studio build tools if it offers them). Then:

```bat
git clone https://github.com/advaitSurajVedant/teensy-autopilot
cd teensy-autopilot\rust
python -m venv .venv
.venv\Scripts\pip install platformio pyserial matplotlib
```

1. **Run the tests.** They need no board: `.venv\Scripts\python tools\test.py`
2. **Plug the Teensy in and open the dashboard:** double-click `rust\tools\test_bench.bat`
3. **Press "Upload Rust flight".** Every sensor, the radio and the SD card show up live. If the upload keeps
   waiting, press the button on the Teensy.

Nothing should be connected to the servo pins while you do this, or at least keep the props off.

## How the software works

Each bus has one task that owns it. The tasks pass copies of the latest sample to the control task, which has no
hardware code in it, so the tests on a PC run the same code that runs on the aircraft.

```mermaid
flowchart LR
  S["sensors task<br/>I2C"] --> C
  G["gps task<br/>UART"] --> C
  R["radio task<br/>UART"] <--> C
  C["control task<br/>100 Hz"] --> O["servo outputs"]
  C --> L["log lines"]
  L --> U["USB console"]
  L --> D["SD card"]
```

One control cycle:

```mermaid
flowchart LR
  I["samples and sticks"] --> E["estimator"] --> V["events"] --> M["flight state"] --> K["control law"] --> X["mixer"] --> P["servo pulses"]
```

## Reference pages

| Page | What it answers |
|---|---|
| [docs/CONTROL.md](docs/CONTROL.md) | What happens in one control cycle, and the rules for arming, modes and failsafe |
| [docs/PARAMETERS.md](docs/PARAMETERS.md) | Every setting: default, range, and when a change applies |
| [docs/LOG_FORMAT.md](docs/LOG_FORMAT.md) | Every line in the USB and SD logs |
| [docs/TASKS.md](docs/TASKS.md) | The tasks, their priorities, and the data they share |
| [docs/DRIVERS.md](docs/DRIVERS.md) | How each device is started, read and recovered, and the radio messages |
| [rust/docs/](rust/docs/) | Rust: architecture, parts list, tests, bench tests, adding a sensor |
| [cpp/docs/](cpp/docs/) | C++: the same pages for that version |

## Branches

Use `main`. New Rust work is done on `agent/bringup`, where the Rust project sits at the top of the repository
instead of in `rust/`. To bring it over:

```sh
git merge -X subtree=rust origin/agent/bringup
```

Every push runs both test suites and builds the Teensy firmware for both versions ([ci.yml](.github/workflows/ci.yml)).
