# Tasks and shared data

This page answers: which tasks run in the flight firmware, how often and at what priority, and through which mailboxes, queues and buffers they pass data.

Checked against the code on 2026-12-15.

Both versions have the same six tasks with the same jobs. C++ runs them as FreeRTOS tasks. Rust runs them as RTIC 2 async tasks on interrupt priorities. In both, a higher number means more urgent.

```mermaid
flowchart LR
  S["sensors task"] -->|samples| C["control task"]
  G["gps task"] -->|samples| C
  R["radio task"] -->|RC| C
  R -->|arm requests| C
  U["usb or console task"] -->|arm requests| C
  C -->|state and status| R
  C -->|log lines| B["USB and SD buffers"]
  S --> B
  G --> B
  R --> B
  B --> U
  B --> D["sd task"]
```

## Tasks, C++

| Task | Priority | Runs | Owns and does |
|---|---|---|---|
| control | 5 | every `1000 / sys.loop_hz` ms, default 10 ms, with `vTaskDelayUntil` | runs one control step, writes the 12 servo outputs, logs `state`, `est`, `ctrl`, `pwm` |
| sensors | 4 | every 2 ms | the I2C bus and its 4 devices. Publishes a sample only while that device is healthy. |
| radio | 4 | every 2 ms | `Serial1` and the MAVLink radio. Telemetry, `rc` lines, `radio` stats at 1 Hz. |
| gps | 3 | every 10 ms | `Serial2` and the GPS. Publishes the latest sample every cycle. |
| usb | 2 | every 5 ms, with `vTaskDelay` | the USB console, `health` lines at 1 Hz, `#dropped`, drains the USB buffer |
| sd | 1 | waits up to 50 ms for lines in the SD buffer | the SD card: writes, flushes, saves `PARAMS.TXT`, `sd` stats at 1 Hz |

From: [flight_main.cpp](../cpp/src/app/flight_main.cpp)

Every task gets a static stack of 2048 `StackType_t` words. The `tasks` console command prints `#task` lines with each task's free stack in bytes, the high-water mark × 4. The control task counts `missed` when it wakes more than 2 periods after its last wake.

## Tasks, Rust

| Task | Priority | Runs | Owns and does |
|---|---|---|---|
| PIT interrupt | 5 | on each timer edge | servo pulse edges |
| LPUART4 interrupt | 4 | every byte | GPS UART |
| LPUART6 interrupt | 4 | every byte | radio UART |
| USB_OTG1 interrupt | 3 | on USB events | USB device |
| control | 3 | every `1e6 / sys.loop_hz` µs, default 10000 µs | runs one control step, writes the servo pulses, logs `state`, `est`, `ctrl`, `pwm`. When late it counts `missed` and starts the next cycle at once. |
| sensors | 2 | sleeps until the next I2C device is due | the I2C bus and its 4 devices, `i2c` lines at 1 Hz |
| radio | 2 | every 2 ms | radio UART, telemetry, `rc`, `radio` and `uart` lines |
| gps | 2 | every 10 ms | GPS UART, `gps` and `uart` lines |
| console | 2 | every 5 ms | USB console, `health` lines and `#dropped` at 1 Hz, drains the USB buffer. Above `sd`, so a missing card can't freeze the console. |
| sd | 1 | every 20 ms | SD card: writes, flushes every 1 s, saves `PARAMS.TXT`, `sd` stats at 1 Hz, the `sd start`, `stop`, `verify` and `status` commands |

From: [flight.rs](../rust/firmware/src/bin/flight.rs), [control.rs](../rust/firmware/src/flight/tasks/control.rs), [sensors.rs](../rust/firmware/src/flight/tasks/sensors.rs), [radio.rs](../rust/firmware/src/flight/tasks/radio.rs), [gps.rs](../rust/firmware/src/flight/tasks/gps.rs), [console.rs](../rust/firmware/src/flight/tasks/console.rs), [sd.rs](../rust/firmware/src/flight/tasks/sd.rs), [flight/mod.rs](../rust/firmware/src/flight/mod.rs)

RTIC dispatches the software tasks through the KPP, GPT1 and GPT2 interrupts. The timer for `sleep` is SysTick at 10 kHz, so a sleep has 100 µs resolution. No per-task stack size is set.

## Shared data, C++

| Object | Type | Size | Writer | Reader | When full or empty |
|---|---|---|---|---|---|
| `imu_box`, `baro_box`, `air_box`, `range_box` | `Mailbox`, FreeRTOS queue of length 1 | 1 sample | sensors | control | overwrite. Read with peek, so the reader keeps the last value. |
| `gps_box` | `Mailbox` | 1 sample | gps | control | same |
| `rc_box` | `Mailbox` | 1 sample | radio | control | same |
| `state_box` | `Mailbox` | 1 `VehicleState` | control | radio | same |
| `status_box` | `Mailbox` | 1 `ControlStatus` | control | radio | same |
| `event_requests` | `Fifo<Event, 8>`, FreeRTOS queue | 8 events | radio (MAVLink command), usb (console `arm`, `disarm`) | control | push fails without waiting when full |
| `usb_lines` | `LineBuffer`, message buffer and mutex | 16384 bytes | every task | usb | the line is dropped and counted. The mutex wait is 1 tick. |
| `sd_lines` | `LineBuffer` | 32768 bytes | every task, only while `log.sd` = 1 | sd | same |
| `save_params_requested` | `volatile bool` | 1 flag | usb | sd | |
| device restart flag | `volatile bool` in each device | 1 flag | usb (console `restart`) | the task that owns the device | |
| GPS UART RX buffer | byte array | 1024 bytes | UART driver | gps | |
| radio UART RX and TX buffers | byte arrays | 2048 bytes each | UART driver, radio | radio, UART driver | |

From: [rtos_util.h](../cpp/src/app/rtos_util.h), [flight_main.cpp](../cpp/src/app/flight_main.cpp), [device.h](../cpp/src/drivers/device.h)

Device health and the flight state are read directly across tasks without a lock: the usb task reads every device's health for the `health` lines, the radio task reads it for `SYS_STATUS`, and the `state` command reads the state byte.

## Shared data, Rust

All shared resources are RTIC `#[shared]` fields. RTIC locks them with priority ceilings.

| Resource | Type | Size | Writers | Readers |
|---|---|---|---|---|
| `settings` | `SettingsStore` with a generation counter | all parameters | console, radio | every task copies it when the counter changes |
| `sensors` | `SensorInputs` | latest sample of each sensor | sensors, gps | control, which also clears `baro_fresh` |
| `rc` | `Option<RcSample>` | 1 sample | radio | control |
| `events` | `Deque<Event, 8>` | 8 events | console, radio | control |
| `vehicle` | `VehicleSnapshot` | 1 | control | radio, console |
| `health` | `DeviceTable` | 6 devices | sensors, gps, radio | console, radio |
| `requests` | `Requests`: restart bits, `save_params`, `sd_command`, `i2c_scan` | flags | console | sensors, gps, radio, sd |
| `logs` | `LogRouter`: USB and SD byte queues | 16384 and 32768 bytes | every task | console drains USB, sd drains SD |
| UART buffers | ring buffers per UART | 4096 bytes RX, 4096 bytes TX | interrupt and task | task and interrupt |

From: [flight.rs](../rust/firmware/src/bin/flight.rs), [io.rs](../rust/firmware/src/flight/io.rs), [logging.rs](../rust/firmware/src/flight/logging.rs), [devices.rs](../rust/firmware/src/flight/devices.rs), [uart.rs](../rust/firmware/src/platform/uart.rs)

The control task moves at most 4 events per cycle from `events` into the step input. It pops a 5th event, finds the list full, and stops; that 5th event is lost. The rest stay queued.

## Differences

| Item | C++ | Rust |
|---|---|---|
| Scheduler | FreeRTOS, preemptive, 6 tasks | RTIC 2, 6 async tasks and 4 interrupt handlers |
| Control loop timing | ms ticks, `vTaskDelayUntil` | µs clock, `sleep_until` |
| Late cycle | counted if more than 2 periods late | counted if any later than the deadline; the schedule restarts from now |
| Sensor publish | I2C sensors only while the device is healthy; gps every cycle | always, with the health flag beside it |
| Radio and GPS UART | `Serial1` and `Serial2` | LPUART6 and LPUART4, the same pins |
| Stack check | `tasks` command | none |

From: [flight_main.cpp](../cpp/src/app/flight_main.cpp), [flight.rs](../rust/firmware/src/bin/flight.rs), [sensors.rs](../rust/firmware/src/flight/tasks/sensors.rs)
