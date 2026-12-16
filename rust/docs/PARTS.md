# Parts

Every part is one folder: `mod.rs` (what it does, in its top comment; its settings, in a
`Config` struct; the code) and `tests.rs` (its tests). To change one thing, open its folder,
change it, and run its tests:

```sh
python tools/test.py <part>            # PC, about a second
python tools/test.py <part> --board    # Teensy: same tests, plus the real hardware
```

`python tools/test.py list` prints this table from the code, so it's always current.
"logic" tests run on the PC and the Teensy; "board" tests need the Teensy and the real
device ([TESTING.md](TESTING.md)).

## The autopilot cycle (`autopilot/src/`)

In the order data flows through `Autopilot::step()`:

| part | what it does | logic | board | change it to... |
|---|---|---:|---:|---|
| `estimation/ahrs` | sensor samples -> vehicle state (attitude, altitude, airspeed) | 3 | | correct the board mounting, try another estimator |
| `modes` | events (RC, health, requests) + the rule table -> flight state | 5 | | change when it arms, fails safe, switches mode (`modes/rules.rs`) |
| `control/sticks` | RC µs -> pilot input (-1..1, throttle 0..1) | 3 | | change channel mapping or deadbands |
| `control/laws` | one control law per mode (manual, stabilize, failsafe) | 4 | | change how a mode flies, add a mode |
| `control/pid` | the PID controller the laws use | 3 | | change the PID itself (gains are parameters) |
| `control/mixer` | roll/pitch/yaw/throttle -> each channel, by `outN.func` | 2 | | add an airframe type (elevons, V-tail, ...) |
| `control/layered` | law + mixer as one `Control` | 3 | | replace the control with one combined algorithm |
| `outputs` | actuator demands -> pulse µs (min/trim/max/rev/disarm) | 2 | | change servo calibration logic |
| `app` | wires the stages together: one whole cycle | 4 | | add a stage, change what feeds what |

## Drivers (`autopilot/src/drivers/`)

| part | device | logic | board | bench plan |
|---|---|---:|---:|---|
| `drivers/i2c` | the I2C bus manager (schedules devices, counts errors) | 5 | 1 | |
| `drivers/ms5611` | MS5611 barometer, I2C 0x77 | 6 | 1 | `baro` |
| `drivers/bno085` | BNO085 IMU (SHTP), I2C 0x4A | 8 | 1 | `imu` |
| `drivers/ms4525do` | MS4525DO airspeed, I2C 0x28 | 6 | 1 | `airspeed` |
| `drivers/vl53l1x` | VL53L1X rangefinder, I2C 0x29 + XSHUT | 6 | 1 | `range` |
| `drivers/gps` | PA1010D GPS, NMEA on Serial2 | 5 | 1 | `gps` |
| `drivers/radio` | ELRS receiver, MAVLink on Serial1 | 12 | 1 | `radio` |
| `drivers/sdio` | SD card over 4-bit SDIO: start-up, block reads and writes | 10 | | `sd` |
| `drivers/servo` | servo pulse timing (which pin changes when) | 2 | | `pwm` |
| `drivers/device` | what every driver shares: sample slot, port stats | 3 | | |

## Services and building blocks

| part | what it does | logic |
|---|---|---:|
| `services/console` | USB text commands (`set`, `params`, `save`, ...) | 3 |
| `services/telemetry` | MAVLink to the ground station: heartbeat, params, arm commands | 4 |
| `services/health_report` | once-a-second `health` lines | 2 |
| `core/time` | `Instant` / `Duration` in µs, `Periodic` timers | 2 |
| `core/health` | one device's health (starting, ok, stale, fault) | 2 |
| `core/params` | named, range-checked parameters | 2 |
| `core/log_line` | CSV log lines | 2 |
| `testkit` | the test helpers and the on-board runner themselves | 5 |
| `messages` | plain data passed between parts (no logic, no tests) | |

## Teensy-only hardware glue (`firmware/src/platform/`)

| part | what it does | board |
|---|---|---:|
| `platform/clock` | the µs clock (GPT2), checked against the CPU's cycle counter | 3 |
| `platform/servo_pwm` | 12 software PWM outputs (PIT interrupt); measures real pulses on pin 2 | 1 |
| `platform/i2c` | the sensor bus (LPI2C1). Its test reads the active timing back | 1 |
| `uart.rs`, `usb.rs` | serial ports and USB: tested through the drivers' board tests | |
| `sd.rs`, `sdio.rs` | the SD logger and the card's SDIO hardware: `python tools/bench.py run sd` | |
| `sd_spi.rs` | the older SPI card driver: `python tools/bench.py run sd_spi` | |

## Recipes

**Change a default setting** (a rate, a gain, an address): the part's `Config` in its
`mod.rs` (`impl Default`). Most can also be changed live: `set <name> <value>` on the USB
console or from a ground station, then `save`.

**Change how a part behaves**: edit its `mod.rs`, then add or adjust a test in its
`tests.rs` that shows the new behaviour, and run `python tools/test.py <part>`.

**Fix a bug**: first write a test in the part's `tests.rs` that fails because of the bug,
then fix it. The test keeps it from coming back, on the PC and on the Teensy.

**Check a sensor**: `python tools/test.py <driver> --board` (a few seconds: is it there,
are its numbers sane); `--sensor` for the full bring-up with plots and a report.

**Add a peripheral**: [ADDING_A_PERIPHERAL.md](ADDING_A_PERIPHERAL.md) (driver folder,
its tests, bench firmware, flight firmware).

**Add a part**: make the folder with `mod.rs` + `tests.rs`, add `pub mod tests;` (gated)
at the end of `mod.rs`, list it in `ALL_TESTS` in `autopilot/src/lib.rs`
([TESTING.md](TESTING.md#a-new-part)).

**Before committing**: `python tools/test.py` (every part on the PC). Before flying:
`python tools/test.py --board` with everything plugged in (props off).
