# Architecture (Rust / RTIC)

Two crates, one rule: **only `firmware` touches hardware.** Everything that decides
anything is in `autopilot`, a `no_std` library that also runs in `cargo test`.

```
firmware/   bin/flight.rs (task table) ── flight/tasks/*.rs (one loop each) ── platform/ (registers)
                │ calls
autopilot/  app/ (the cycle) ── estimation/ modes/ control/ outputs/ ── drivers/ services/ core/
```

## What runs on the Teensy

`firmware/src/bin/flight.rs` is the program. RTIC generates `main()`; `init()` runs
once, then six tasks each loop forever at their own rate. Higher priority preempts lower.

| task | prio | runs | owns | file |
|---|---|---|---|---|
| PIT irq | 5 | every servo edge | servo pins | `platform/servo_pwm/` |
| UART irqs | 4 | every byte | UART buffers | `platform/uart.rs` |
| USB irq | 3 | on USB events | USB stack | `platform/usb.rs` |
| **control** | 3 | `sys.loop_hz` (100 Hz) | the autopilot, servo pulses | `flight/tasks/control.rs` |
| sensors | 2 | when an I2C device is due | I2C bus + 4 devices | `flight/tasks/sensors.rs` |
| radio | 2 | every 2 ms | ELRS UART, telemetry | `flight/tasks/radio.rs` |
| gps | 2 | every 10 ms | GPS UART | `flight/tasks/gps.rs` |
| console | 2 | every 5 ms | USB console, log output, health | `flight/tasks/console.rs` |
| sd | 1 | every 20 ms | SD card | `flight/tasks/sd.rs` |

Task files only schedule and move data: wait, copy shared data in, call the autopilot
crate, copy results out. The shared data is declared in `flight.rs` (`#[shared]`), and
each task lists what it touches, so RTIC checks at compile time that nothing is shared
without a lock.

## The main loop

`flight/tasks/control.rs`, every 1/`sys.loop_hz`:

```rust
let input = io::read_inputs(...);                 // latest samples, RC, arm requests
let out = autopilot.step(&settings.autopilot, &input, now);
servo_pwm::write_all(&out.pulses);
io::publish(&out, ...);                           // vehicle state -> telemetry, logs
```

## One autopilot cycle

`Autopilot::step()` (`autopilot/src/app/autopilot.rs`) wires the stages; each stage is
its own module:

```
sensors ─▶ estimation ─▶ vehicle state ──────────┐
RC ─────▶ modes (events + rule table) ─▶ mode ───┤
RC ─────▶ sticks ───────────────────────▶ pilot ─┴▶ control ─▶ actuators ─▶ outputs ─▶ µs pulses
```

| stage | module | interface | today |
|---|---|---|---|
| estimation | `estimation/` | `trait Estimator` | `AhrsEstimator` (BNO085 fusion + baro + airspeed) |
| modes | `modes/` | `rules.rs` table | Boot → Preflight → Disarmed → Manual / Stabilize / Failsafe |
| control | `control/` | `trait Control` | `Layered<StandardLaws, SurfaceMixer>` |
| outputs | `outputs/` | function | servo calibration, disarmed values |

The algorithms are type aliases at the top of `autopilot.rs`:

```rust
pub type FlightEstimator = AhrsEstimator;
pub type FlightControl = Layered<StandardLaws, SurfaceMixer>;
```

Each trait has `type Config`, so swapping an algorithm swaps its parameters too.

### Control is one stage

The autopilot only sees `Control`: mode + vehicle state + pilot input → one `Actuator`
per channel (`Off`, `Centered(-1..1)`, `Range(0..1)` or an exact `Pulse(µs)`).

- `Layered<L, M>` is the two-layer version: a `ControlLaw` (per mode: manual, stabilize,
  failsafe) gives an `AxisCommand` (roll/pitch/yaw/throttle), a `Mixer` maps it onto
  channels by `outN.func`.
- A combined algorithm (one that allocates surfaces itself) implements `Control`
  directly. `control/layered/tests.rs` has a small example
  (`a_single_algorithm_plugs_into_the_same_place`).

`outputs` turns actuator demands into pulse widths with each channel's calibration and
holds the disarmed values. It depends on the servos, not on the control algorithm.

## Rules the code follows

1. **One owner per bus.** The I2C bus belongs to the sensors task (through the I2C
   manager), each UART to its task, the SD card to the sd task. Drivers are only called
   by their owner, so they need no locks.
2. **Driver steps are bounded.** Multi-step sequences (reset → wait → configure) are state
   machines; each `poll()` does a few synchronous, timeout-bounded bus transactions
   and returns. Conversion waits belong between polls, not in busy loops.
3. **Drivers don't know about tasks, logging or each other.** A driver keeps a copy of
   its config (`configure()`), gets `now`, publishes samples into a `Slot`.
4. **Time is µs.** `Instant` (since boot, u64, never wraps) and `Duration` are separate
   types, so ms/µs mix-ups don't compile. Parameters keep human units (`*_ms`, `*_hz`)
   and convert where they're used. Logs stamp every line `t_us`.
5. **Everything tunable is a parameter.** Defined next to the field it controls with
   `impl_params!` (name, range, help, LIVE / RESTART / REBOOT). The console, MAVLink and
   PARAMS.TXT all use the same list.

## The I2C manager

`autopilot/src/drivers/i2c/`. One instance owns the bus; drivers implement
`I2cDriver` and say when they next want it:

```rust
fn poll(&mut self, bus: &mut B, now: Instant) -> Instant;   // "read the conversion in 9 ms"
```

`run()` polls whichever devices are due, earliest first, and returns when the next one
is due; the sensors task sleeps until then (100 µs resolution). It also:

- charges every transaction and error to the device that made it, and times each poll
  (`i2c` log stream: transactions, errors, worst poll µs, bus load %);
- refuses two devices on one address (`check()`);
- restarts a device by name (`restart imu`) without touching the others;
- scans the bus (`i2c scan` on the console).

UART devices have one owner each and need no scheduling; the port counts bytes,
overruns and errors (`uart` log stream).

## Logging

Every line is CSV: `<stream>,<t_us>,<fields...>`. `#schema` lines name the fields;
`#cmd` / `#param_set` lines record every console command and change. The same lines
go to USB and to `LOGnnnn.CSV` on the SD card. `tools/bench.py` reads them.

## RTIC

No homemade RTOS: [RTIC 2](https://rtic.rs) runs tasks on interrupt priorities and
proves at compile time that shared data is locked correctly. Task sleeps use SysTick at
10 kHz; time comes from GPT2 (1 µs).

| platform file | what |
|---|---|
| `i2c.rs` | LPI2C1 at 100/400 kHz, pin-low timeout, recovery after errors |
| `uart.rs` | interrupt-driven RX/TX ring buffers, traffic counters |
| `usb.rs` | USB CDC serial; opening it at 134 baud reboots into the bootloader (upload without the button) |
| `servo_pwm/` | 12 servo outputs on any pins: PIT-timed edges from `FrameScheduler` |
| `sd.rs` | the SD logger and PARAMS.TXT, FAT16/FAT32 via `embedded-sdmmc` |
| `sdio.rs` | the card itself over 4-bit SDIO (uSDHC1). The protocol is in `autopilot/src/drivers/sdio/` |
| `sd_spi.rs` | the older bit-banged SPI card driver, only with `--features sd-spi` |
| `clock/` | `now()`: the µs clock |

## Parts and tests

Every part is a folder with the same two files: `mod.rs` (what it does in its top
comment, its `Config`, the code) and `tests.rs` (its tests). The tests run on the PC
(`cargo test`) and, unchanged, on the Teensy (the `selftest` firmware), and drivers add
tests against the real hardware. One command for all of it: `python tools/test.py <part>
[--board]`. [TESTING.md](TESTING.md) explains it; [PARTS.md](PARTS.md) lists every part.

The selftest firmware gets more ITCM than the flight firmware (320 KB vs 192 KB, set in
`firmware/build.rs`) because it carries every test. The flight firmware's code is close to its
192 KB: if it outgrows that, give it more ITCM the same way.

See [EXTENDING_THE_AUTOPILOT.md](EXTENDING_THE_AUTOPILOT.md) for the file-level change map and proposed incremental restructuring.

See also: [CONTROL.md](../../docs/CONTROL.md), [PARAMETERS.md](../../docs/PARAMETERS.md), [LOG_FORMAT.md](../../docs/LOG_FORMAT.md), [TASKS.md](../../docs/TASKS.md), [DRIVERS.md](../../docs/DRIVERS.md).
