# Raven autopilot V0 for the Teensy 4.1

Flight software for a fixed-wing avionics board, written twice with the same structure:
once in **C++ on FreeRTOS** and once in **Rust on RTIC**. Both read the same sensors and pass the same bench tests.
Their logs share stream and field names, but C++ writes time as `t_ms` and Rust as `t_us`, and each writes a few lines the other does not ([docs/LOG_FORMAT.md](docs/LOG_FORMAT.md)).
The GPS and radio UARTs are swapped between the versions ([docs/DRIVERS.md](docs/DRIVERS.md)).

| Folder | What it is | Status |
|---|---|---|
| [`cpp/`](cpp/) | C++ / FreeRTOS firmware, PlatformIO build. The primary version for V0. | Compiles; unit tests pass |
| [`rust/`](rust/) | Rust / RTIC firmware, Cargo build. Same layout, kept as the option for V1. | Compiles; unit tests pass |

Unit tests: 35 pass in C++ and 105 in Rust (run on a PC, 2026-12-03). Neither version has flown. Why C++ is primary: [cpp/docs/RUST_VS_CPP.md](cpp/docs/RUST_VS_CPP.md).

## Hardware

```mermaid
flowchart LR
  subgraph i2c["I2C bus (pins 18, 19)"]
    IMU["BNO085 AHRS<br/>0x4A"]
    BARO["MS5611 barometer<br/>0x77"]
    AIR["MS4525DO airspeed<br/>0x28"]
    RNG["VL53L1X rangefinder<br/>0x29"]
  end
  GPS["PA1010D GPS<br/>UART, NMEA"]
  RC["ELRS receiver<br/>UART, MAVLink"]
  T["Teensy 4.1"]
  SD["microSD"]
  PWM["12 PWM outputs<br/>servos, ESC"]
  IMU --> T
  BARO --> T
  AIR --> T
  RNG --> T
  GPS --> T
  RC <--> T
  T --> SD
  T --> PWM
```

C++ drives the microSD slot over SDIO; Rust drives the same slot in SPI mode. The GPS and radio UART pins differ between the versions: see [docs/DRIVERS.md](docs/DRIVERS.md).

## Software

Each bus has one owner task. Tasks pass copies of the latest sample, never pointers. The control
pipeline has no RTOS or hardware in it, so the unit tests on a PC run the same code the aircraft runs.

```mermaid
flowchart LR
  S["sensors task<br/>owns I2C"] --> C
  G["gps task<br/>owns its UART"] --> C
  R["radio task<br/>owns its UART"] <--> C
  C["control task"] --> O["servo outputs"]
  C --> L["log lines"]
  L --> U["usb task<br/>console"]
  L --> D["sd task<br/>CSV log"]
```

```mermaid
flowchart LR
  I["sensor inputs"] --> E["estimator"] --> V["event detector"] --> M["state machine"] --> K["controller"] --> X["mixer"] --> P["PWM pulses"]
```

More detail: [cpp/docs/ARCHITECTURE.md](cpp/docs/ARCHITECTURE.md),
[rust/docs/ARCHITECTURE.md](rust/docs/ARCHITECTURE.md).

## Bring-up and tests

Both versions carry the same three levels of test:

| Level | Runs on | C++ | Rust |
|---|---|---|---|
| Unit tests | your PC, no board | `cd cpp && python tools/host_tests.py` | `cd rust && cargo test -p autopilot` |
| Bench test, one peripheral | the board with one sensor plugged in | `cd cpp && python tools/bench.py run baro` | `cd rust && python tools/bench.py run baro` |
| System bench | the full board | `python tools/bench.py run system` | `python tools/bench.py run system` |

A bench run uploads a small firmware for one peripheral, records its output, changes settings,
checks rates and values, and writes a report. See `docs/BENCH_TESTING.md` in either folder.

## Documentation

| Page | What it answers |
|---|---|
| [docs/CONTROL.md](docs/CONTROL.md) | One control cycle: estimator, events, state machine, control laws, mixer, outputs. Both versions. |
| [docs/PARAMETERS.md](docs/PARAMETERS.md) | Every flight parameter: default, unit, range, when it applies. Both versions. |
| [docs/LOG_FORMAT.md](docs/LOG_FORMAT.md) | Every log line on USB and SD, and how the two versions differ. |
| [docs/TASKS.md](docs/TASKS.md) | The tasks, priorities, mailboxes, queues and buffers. Both versions. |
| [docs/DRIVERS.md](docs/DRIVERS.md) | Each device driver, and the radio's MAVLink messages and parameter protocol. Both versions. |
| [cpp/README.md](cpp/README.md) | C++ version: hardware, quick start, where things are, common changes, status. |
| [cpp/docs/ARCHITECTURE.md](cpp/docs/ARCHITECTURE.md) | C++ version: data flow, modularity rules, health, state machine, log format, FreeRTOS. |
| [cpp/docs/TESTING.md](cpp/docs/TESTING.md) | C++ host tests: groups, fakes, simulated bench, sanitizers, count. |
| [cpp/docs/BENCH_TESTING.md](cpp/docs/BENCH_TESTING.md) | C++ bench tests, one peripheral at a time. |
| [cpp/docs/SENSOR_CONFIGURATIONS.md](cpp/docs/SENSOR_CONFIGURATIONS.md) | Sensor settings and how each is checked on the bench. |
| [cpp/docs/DASHBOARD.md](cpp/docs/DASHBOARD.md) | The C++ sensor dashboard firmware and PC tool. |
| [cpp/docs/ADDING_A_PERIPHERAL.md](cpp/docs/ADDING_A_PERIPHERAL.md) | How to add a device to the C++ version. |
| [cpp/docs/RUST_VS_CPP.md](cpp/docs/RUST_VS_CPP.md) | Why C++ is the primary version for V0. |
| [cpp/bench_results/README.md](cpp/bench_results/README.md) | Where C++ bench runs write their reports. |
| [rust/README.md](rust/README.md) | Rust version: hardware, quick start, what runs, where things are, common changes, status. |
| [rust/docs/ARCHITECTURE.md](rust/docs/ARCHITECTURE.md) | Rust version: crates, tasks, one autopilot cycle, I2C manager, logging, RTIC. |
| [rust/docs/PARTS.md](rust/docs/PARTS.md) | Every Rust part and its folder. |
| [rust/docs/TESTING.md](rust/docs/TESTING.md) | Rust tests on the PC and on the board. |
| [rust/docs/BENCH_TESTING.md](rust/docs/BENCH_TESTING.md) | Rust bench tests, one peripheral at a time. |
| [rust/docs/ADDING_A_PERIPHERAL.md](rust/docs/ADDING_A_PERIPHERAL.md) | How to add a device to the Rust version. |
| [rust/bench_results/README.md](rust/bench_results/README.md) | Where Rust bench runs write their reports. |

## How this repository is developed

`main` is the only long-lived branch. A change starts on a short branch from `main`
(for example `baro-tests`), and is merged back when its tests pass.

| Branch | What it added |
|---|---|
| `cpp` | The C++ / FreeRTOS firmware |
| `rust` | The Rust / RTIC firmware |
| `ci-and-docs` | One CI workflow for both versions; this README |
| `more-docs` | Reference pages in `docs/`, the C++ testing and dashboard pages, the Documentation table |
