# Architecture

There are two crates. `autopilot` makes every decision and has no hardware in it, so it runs on a PC. `firmware` is
everything that touches the Teensy.

```mermaid
flowchart LR
  F["firmware: bin/flight.rs<br/>tasks and shared data"] --> T["firmware: flight/tasks/<br/>one loop each"]
  T --> A["autopilot: app/<br/>one control cycle"] --> S["autopilot: estimation/,<br/>modes/, control/, outputs/"]
  T --> D["autopilot: drivers/, services/"]
  T --> P["firmware: platform/<br/>the hardware"]
```

## Tasks

`firmware/src/bin/flight.rs` is the program. [RTIC](https://rtic.rs) starts six tasks, and each one loops forever at
its own rate. A higher priority interrupts a lower one.

| Task | Priority | Runs | Owns |
|---|---|---|---|
| servo timer interrupt | 5 | at every pulse edge | the servo pins |
| serial port interrupts | 4 | on every byte | the GPS and radio buffers |
| USB interrupt | 3 | on USB events | USB |
| **control** | 3 | 100 times a second (`sys.loop_hz`) | the control loop |
| sensors | 2 | when the next I2C sensor is due | the I2C bus and its four sensors |
| radio | 2 | every 2 ms | the receiver and telemetry |
| gps | 2 | every 10 ms | the GPS |
| console | 2 | every 5 ms | USB commands, log output, health reports |
| sd | 1 | every 20 ms | the SD card |

Tasks only share what's under `#[shared]` in `flight.rs`. Each task lists what it uses, and the compiler refuses
anything that's shared without a lock. A lock holds up every other task that uses the same data, so copy what you need
and let go. Never read or write a device inside one.

## The control loop

`flight/tasks/control.rs`, 100 times a second:

```rust
let input = io::read_inputs(...);                           // samples, sticks, arm requests
let out = autopilot.step(&settings.autopilot, &input, now); // decide
servo_pwm::write_all(&out.pulses);
io::publish(&out, ...);                                     // for telemetry and the log
```

`Autopilot::step()` runs the stages described in [CONTROL.md](../../docs/CONTROL.md). Two of them can be swapped by
changing one line at the top of `autopilot/src/app/autopilot.rs`:

```rust
pub type FlightEstimator = AhrsEstimator;
pub type FlightControl = Layered<StandardLaws, SurfaceMixer>;
```

`Layered` is a control law plus a mixer. An algorithm that does both at once implements `Control` directly. There's a
small example in `control/layered/tests.rs` (`a_single_algorithm_plugs_into_the_same_place`).

## Rules the code follows

1. **One owner per bus.** Only the task that owns a bus calls its drivers, so drivers need no locks.
2. **A driver never waits.** Each `poll()` does one short step and says when it wants to be called again.
3. **Drivers know nothing else.** They get the time and a bus, and publish samples. They don't log, and they don't
   call each other. That's why the same driver runs in the flight firmware, the bench firmware and the tests.
4. **Time is in microseconds.** `Instant` and `Duration` are types, so mixing up units doesn't compile.
5. **Everything tunable is a parameter**, defined next to the field it sets (`impl_params!`). The console, the radio
   and `PARAMS.TXT` all use that one list.

## The I2C bus

`autopilot/src/drivers/i2c/` runs the four sensors. It calls whichever one is due and lets the task sleep until the
next one. It also counts transactions and errors per sensor (the `i2c` log stream), restarts one sensor without
touching the others, and scans the bus.

### I2C timing

The BNO085 and the VL53L1X didn't work with the timing the board library uses by default. They do with the timing of
Arduino's `Wire`, so `platform/i2c.rs` and `board.rs` copy that: a 24 MHz clock, the same bit timing, filters and
pull-ups, and a 15 ms limit on how long a sensor may hold the clock low.

- **Don't use the library's `board::lpi2c`.** It assumes an 8 MHz clock.
- Only 100 and 400 kHz have timings.
- An upload can reset the Teensy in the middle of a transfer and leave a sensor holding the bus. When the bus is
  stuck, the firmware clocks SCL until the sensor lets go.
- `python tools/test.py platform/i2c --board` reads the settings back and checks them.

## Memory

The code runs from fast memory (ITCM). teensy4-bsp's linker script always sets 192 KB of it aside for code, and **the
flight firmware already uses 189 KB.** The rest of the Teensy is mostly empty:

| Memory | Size | Used by `flight` |
|---|---|---|
| Fast, for code (ITCM) | 192 KB | 189 KB |
| Fast, for data (DTCM) | 320 KB | 118 KB, with a 64 KB stack |
| Slower RAM (OCRAM) | 512 KB | 83 KB |
| Flash | 7936 KB | 260 KB |

The C++ version doesn't have this limit. The Arduino tools set aside as much as its code needs.

When the code stops fitting, the linker says:

```
error: section '.text' will not fit in region 'ITCM': overflowed by 6508 bytes
```

Then change one line in `firmware/build.rs`, so `flight` uses the same layout as the `selftest` firmware (320 KB for
code):

```rust
println!("cargo:rustc-link-arg-bin=flight=-Tselftest_link.x");   // was -Tt4link.x
```

The selftest firmware has run on the board with that layout. The flight firmware links with it, but hasn't been run
that way.
