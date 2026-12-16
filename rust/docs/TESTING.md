# Testing

Every part of the autopilot has its tests in one file, next to its code:

```
autopilot/src/drivers/ms5611/
  mod.rs     the driver
  tests.rs   its tests
```

and one command runs them, wherever you want:

```sh
python tools/test.py ms5611            # on your PC (cargo test), no board, ~1 s
python tools/test.py ms5611 --board    # on the Teensy: same tests + the real sensor
python tools/test.py ms5611 --sensor   # long bring-up with live plots and a report (bench.py)
python tools/test.py                   # every part, on the PC
python tools/test.py list              # every part, how many tests, what they need
```

The name is matched against part folders and test names, so `pid`, `control/`, `drivers/`
or `failsafe` all work.

## Two kinds of test

| kind | written as | runs on | talks to |
|---|---|---|---|
| **logic** | `fn name() -> TestResult` | PC **and** Teensy | fakes: `FakeI2c`, `FakeUart`, `FakePin`, fake chips |
| **on_board** | `fn name(board: &mut Board) -> TestResult` | Teensy only | the real I2C bus, UARTs, XSHUT pin, clock |

Logic tests are the same code on both: on the PC they catch logic bugs in a second; on the
Teensy they also catch what only the real CPU shows (stack use, float behaviour, speed: every
result line has the test's run time on the 600 MHz Cortex-M7). On_board tests check the part
against the real hardware: the sensor answers, its numbers make sense, the timing is right.

| part | on_board test | needs |
|---|---|---|
| drivers/i2c | `sensors_answer_on_the_bus` | baro, IMU, airspeed sensor on the bus |
| drivers/ms5611 | `reads_room_pressure` | MS5611 |
| drivers/bno085 | `gives_a_unit_quaternion` | BNO085, board still |
| drivers/ms4525do | `reads_still_air` | MS4525DO, pitot out of drafts |
| drivers/vl53l1x | `measures_a_distance` | VL53L1X + XSHUT, something 10 cm - 2 m away |
| drivers/gps | `module_sends_nmea` | GPS on Serial2 (no satellites needed) |
| drivers/radio | `receives_rc_from_the_transmitter` | ELRS receiver, transmitter bound |
| platform/clock | 3 tests: µs clock vs CPU cycles, delays | nothing |
| platform/servo_pwm | `pulses_have_the_right_width_and_rate` | **nothing on output 1: unplug the ESC** |

A missing device is a FAIL that says what to check ("no samples: MS5611 not answering at 0x77
(SDA 18, SCL 19, 3.3 V)?"). `--board --only logic` runs just the logic tests on the Teensy,
`--only board` just the hardware ones.

For the longer checks with phases, config changes and plots (rates, noise, recovery after
unplugging), use the bench plans: `python tools/test.py ms5611 --sensor` runs
`tools/bench.py run baro` ([BENCH_TESTING.md](BENCH_TESTING.md)).

## Writing a test

A part's `tests.rs` starts by listing its tests; everything else is plain functions:

```rust
//! Tests for the PID controller. PC: `python tools/test.py pid`. Teensy: `python tools/test.py pid --board`.
use super::*;
use crate::testkit::prelude::*;

crate::cases!("control/pid": p_i_d_terms, integral_and_output_are_clamped, reset_clears_the_integral);

fn gains() -> PidGains {
    PidGains { kp: 2.0, ki: 1.0, kd: 0.5, i_limit: 0.1, out_limit: 1.0 }
}

fn p_i_d_terms() -> TestResult {
    let mut pid = Pid::default();
    // P: 2 * 0.1, I: 1 * 0.1 * 0.01
    ensure_near!(pid.update(&gains(), 0.1, 0.0, 0.01), 0.201, 1e-6);
    Ok(())
}
```

1. Write the function. Use the `ensure*!` macros, not `assert!` (they return the failure
   instead of panicking, so the Teensy reports it and goes on to the next test):

   | macro | checks |
   |---|---|
   | `ensure!(cond)`, `ensure!(cond, "msg {}", x)` | a condition |
   | `ensure_eq!(a, b)` | equal; prints both |
   | `ensure_near!(a, b, tol)` | within `tol` |
   | `some!(option)` | gives the value, or fails |

2. Add its name to the part's `cases!(...)` list. That's it: `cargo test` runs it, and so does
   the Teensy.

Test code is compiled for the Teensy too, so it only uses `core` and `heapless` (no `Vec`,
`String`, `format!`, `println!`): `heapless::Vec<u8, 64>` instead of `Vec<u8>`.

### Faking hardware

| fake | stands in for | example |
|---|---|---|
| `FakeI2c::new(\|addr, written, read\| ...)` | an I2C bus; the closure plays the chips | `drivers/ms4525do/tests.rs` |
| `FakeBaro`, `encode4525`, `Chip` (vl53l1x) | a whole sensor chip | `drivers/ms5611/tests.rs` |
| `FakeUart` (`feed`, `sent`, `tx`) | a serial port | `drivers/gps/tests.rs` |
| `FakePin(&cell)` | an output pin (XSHUT) | `drivers/vl53l1x/tests.rs` |
| `CaptureLog` | the USB log (check printed lines) | `services/console/tests.rs` |
| `ms(t)` | a time, for driving a driver's `poll(.., now)` by hand | everywhere |

Fake chips are `pub` so other parts' tests can reuse them (the I2C manager tests use
`FakeBaro` and `encode4525`).

### An on_board test

```rust
crate::cases!("drivers/ms5611":
    crc_and_compensation_match_datasheet,
    board_test_passes_on_a_fake_chip;      // <- logic: tries the board test below on the PC
    on_board: reads_room_pressure,         // <- Teensy only
);

fn reads_room_pressure(board: &mut Board) -> TestResult {
    let mut baro = Ms5611::new();
    let mut samples = 0;
    board.run_i2c(&mut baro, 500, |b| samples += b.slot.take().is_some() as u32);
    ensure!(samples >= 10, "{samples} samples: is the MS5611 plugged in (0x77)?");
    Ok(())
}

fn board_test_passes_on_a_fake_chip() -> TestResult {
    let mut chip = FakeBaro::new();
    simulate(|addr, w, r| chip.handle(addr, w, r)).run(reads_room_pressure)
}
```

`Board` has the real `i2c` bus, the `gps` and `radio` UARTs, the `xshut` pin and `now`.
`board.run_i2c(driver, ms, each)` runs an I2C driver exactly like the flight firmware does;
`board.poll_for(ms, step)` loops until `step` returns true (for UART drivers).

`simulate(...)` gives the same test a fake board, with a clock that jumps 50 µs per read, so
it runs instantly on the PC. Every driver has one (`board_test_passes_on_a_fake_chip`): the
hardware test's logic is checked before it ever meets a sensor. (It already caught one bug:
the GPS test counted samples in a way that only worked if sentences arrived one by one.)

### A new part

1. Make the folder: `<area>/<part>/mod.rs` and `<area>/<part>/tests.rs`.
2. In `mod.rs`, at the end:
   ```rust
   #[cfg(any(test, feature = "testkit"))]
   pub mod tests;
   ```
3. In `autopilot/src/lib.rs`, add `<area>::<part>::tests::PART,` to `ALL_TESTS`.
   (`cargo test` fails with a message telling you this if you forget, so the Teensy never
   silently skips a part.)

Firmware-only parts (hardware glue in `firmware/src/platform/`) only have on_board tests:
`autopilot::cases!("platform/clock": on_board: counts_microseconds, ...)`, gated with
`#[cfg(feature = "selftest")]`, listed in `FIRMWARE_TESTS` in `firmware/src/lib.rs`.

## On the Teensy: what happens

`--board` builds and uploads the **selftest** firmware (`pio run -e selftest -t upload`,
`firmware/src/bin/selftest.rs`), asks it which tests match, shows what hardware they need,
sends `run <filter>` and prints each result as it arrives:

All upload paths (including direct PlatformIO and `tools/bench.py`) try the loader
up to three times, waiting three seconds between failures. Each loader attempt
times out after 30 seconds; if all three wait for the board, press its program
button. A successful upload still needs a serial `#hello,selftest,...` response
to prove that the application booted.

```
PASS  control/pid          p_i_d_terms                                           0.01 ms
FAIL  drivers/ms5611       reads_room_pressure                          [board]  500.12 ms
      autopilot/src/drivers/ms5611/tests.rs:135: failed `samples > 0`: no samples: MS5611 not answering at 0x77 (SDA 18, SCL 19, 3.3 V)?

93 passed, 1 failed.  Report: bench_results/selftest/20261120-201053/report.md
```

- **CRASH**: the board reset during that test (a panic resets the MCU, see
  `firmware/src/panic_handler.rs`). The test that was running is named.
- **HUNG**: no output for 30 s (`--timeout`); usually a driver waiting forever on a bus.
- Every run is saved (report.md, report.json, session.log) with the git commit, so a
  result can be traced to the exact code.

The selftest firmware's console can also be used by hand (any serial monitor, 115200):
`run pid`, `run drivers/ board`, `list`, `hello`. The lines it prints are described in
`autopilot/src/testkit/runner.rs`.

## Without a board

- `python tools/test.py` is the everyday check; run it before every commit.
- The whole `--board` flow can be tried on the PC (Linux/macOS): the
  `selftest_host` example answers like the Teensy (logic tests only):
  ```sh
  python tools/sim_pty.py cargo run -q -p autopilot --example selftest_host --features testkit
  python tools/test.py control --board --no-upload --port /dev/pts/N
  ```
- `tools/sim_pty.py` + `examples/sim_bench_baro.rs` do the same for the bench tool.

## Hardware bring-up findings

Bugs that only showed up on the real board, between 2026-11-29 and 2026-12-06. If something similar comes
back, start here.

| What happened | Why | What fixed it |
|---|---|---|
| The board panicked before USB started | RTIC already owns the peripherals, and the board setup took them a second time | pass `cx.device` into the board setup |
| The PC saw the USB device but no data went through | the USB endpoints need `bus.configure()` once the device is configured | done in `platform/usb.rs`. After an upload, check for the `#hello` line, not just the COM port |
| Time ran 24 times too slow | the BSP sets PERCLK to 1 MHz, not 24 MHz | the clock divider comes from `PERCLK_FREQUENCY`. The clock tests compare it with the CPU's cycle counter |
| Servo pulses were 17 µs too long | each edge was timed from the last one, so interrupt time added up | edges use absolute deadlines |
| Scanning the bus upset the sensors | the scan read a byte, which uses up a sensor's packet | the scan only sends the address |
| The IMU sent a few samples, then bus errors | the BNO085 is [known to be picky](https://learn.adafruit.com/i2c-addresses/troublesome-chips) about I2C timing on this chip | the same clock, timing, filters and pull-ups as Arduino's `Wire`. These went in together, so it isn't known which one mattered most |
| The IMU lost its place at boot | its first packet is 276 bytes, longer than the buffer | packets are read in 28-byte pieces, and long ones are read to the end |
| The whole I2C bus was stuck after an upload | the upload reset the Teensy in the middle of a transfer, and a sensor kept holding SDA low | at startup the firmware clocks SCL up to nine times and sends a STOP |
| The rangefinder never answered, or hung | it was probed too soon after reset, its library misread the boot status, and calibration waited forever | wait 5 ms, check only bit 0 of the status, give calibration 500 ms |
| The GPS went silent after a baud change and restart | the driver assumed 9600 baud, but the module keeps its speed | a restart keeps the current baud |
| The UART overrun count grew with every byte | `imxrt-hal` 0.6.1 mixes FIFO bits into the status | the driver reads the status register directly |
| The SD card never started in SPI mode | chip select went high between the bytes of one command | fixed, then replaced by SDIO. After any SPI-mode firmware, unplug the Teensy once or SDIO won't see the card |
| A missing SD card froze the console for tens of seconds | both tasks had the same priority | the card gets two seconds to start, and the console runs above the SD task |

`--auto` bench runs skip the steps that need a person (placing a target, turning the board), so a skipped step
isn't a pass.
