# Architecture (C++)

```
 BNO085, MS5611, MS4525DO, VL53L1X ── sensors task ──┐
 GPS ──────────────────────────────── gps task ──────┤ latest samples
 receiver ─────────────────────────── radio task ────┤ sticks, arm requests
                                                     ▼
                                     control task: FlightCore::step() ──► servo outputs
 every task ── log lines ──► usb task and sd task
```

`FlightCore::step()` (`src/app/flight_core.cpp`) is the whole control cycle. It has no RTOS and no hardware in it, so the
unit tests run the same code. The stages are in [CONTROL.md](../../docs/CONTROL.md).

## Tasks

`src/app/flight_main.cpp` starts six FreeRTOS tasks. A higher number is more urgent.

| Task | Priority | Runs | Owns |
|---|---|---|---|
| control | 5 | 100 times a second (`sys.loop_hz`) | the servo outputs |
| sensors | 4 | every 2 ms | I2C and its four sensors |
| radio | 4 | every 2 ms | the receiver and telemetry |
| gps | 3 | every 10 ms | the GPS |
| usb | 2 | every 5 ms | the console, health reports, log output |
| sd | 1 | when there's something to write | the SD card |

Tasks never share pointers. They pass copies through the types in `src/app/rtos_util.h`: `Mailbox` (the latest value),
`Fifo` (arm requests) and `LineBuffer` (log lines). All stacks and queues are static. `tasks` on the console prints each
task's free stack.

## Rules the code follows

1. **One owner per bus.** Only that task calls its drivers, so drivers need no locks.
2. **Drivers don't wait.** Long sequences continue on the next `poll()`. The exception is Adafruit's BNO085 library,
   which blocks for a few hundred ms when the sensor starts.
3. **Drivers know nothing else.** They get the time and publish samples. They don't log and don't call each other.
4. **Everything tunable is a parameter**, registered by the module that uses it.

FreeRTOS comes from [freertos-teensy](https://github.com/tsandmann/freertos-teensy). All library versions are pinned in
`platformio.ini`.
