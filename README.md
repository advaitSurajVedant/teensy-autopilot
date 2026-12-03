# Raven autopilot V0 for the Teensy 4.1

Flight software for a fixed-wing avionics board, written twice with the same structure:
once in **C++ on FreeRTOS** and once in **Rust on RTIC**. Both read the same sensors, write the
same log format and pass the same bench tests, so the two can be compared on the same hardware.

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
  SD["microSD<br/>SDIO"]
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

## How this repository is developed

`main` is the only long-lived branch. A change starts on a short branch from `main`
(for example `baro-tests`), and is merged back when its tests pass.

| Branch | What it added |
|---|---|
| `cpp` | The C++ / FreeRTOS firmware |
| `rust` | The Rust / RTIC firmware |
| `ci-and-docs` | One CI workflow for both versions; this README |
