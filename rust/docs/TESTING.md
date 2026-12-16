# Testing

Every part has its tests in `tests.rs`, next to its code in `mod.rs`. One command runs them:

```sh
python tools/test.py                    # every part, on the PC. Run this before every commit.
python tools/test.py ms5611             # one part
python tools/test.py ms5611 --board     # on the Teensy, plus the real sensor
python tools/test.py list               # every part, its tests, and what they need
```

The name can be any piece of a part's folder or of a test, so `pid`, `drivers/` and `failsafe` all work.

| Kind | Runs on | Uses |
|---|---|---|
| logic tests | the PC and the Teensy, the same code | fake buses, fake chips, and a clock the test moves by hand |
| board tests | only the Teensy | the real sensor, serial port or pin |

**What no test covers:** whether a sensor's values are accurate, the control gains, and the servo outputs beyond one
pulse on pin 2, which the Teensy measures itself.

## On the Teensy

`--board` uploads a firmware with all the tests in it, says what has to be connected, and prints each result:

```
PASS  control/pid          p_i_d_terms                                           0.01 ms
FAIL  drivers/ms5611       reads_room_pressure                          [board]  500.12 ms
      ...: no samples: MS5611 not answering at 0x77 (SDA 18, SCL 19, 3.3 V)?
```

- `--only logic` or `--only board` runs one kind.
- CRASH means the board restarted during that test. HUNG means nothing came for 30 s.
- **The servo test puts a pulse on pin 2. Disconnect any ESC first.**
- Each run is saved in `bench_results/selftest/<date-time>/report.md`.

For longer checks with graphs, use the [bench tests](../../docs/BENCH_TESTING.md).

## Writing a test

```rust
use super::*;
use crate::testkit::prelude::*;

crate::cases!("control/pid": reset_clears_the_integral, my_new_test);   // every test has to be in this list

fn my_new_test() -> TestResult {
    let mut pid = Pid::default();
    let gains = PidGains { kp: 2.0, ki: 1.0, kd: 0.5, i_limit: 0.1, out_limit: 1.0 };
    ensure_near!(pid.update(&gains, 0.1, 0.0, 0.01), 0.201, 1e-6);
    Ok(())
}
```

- Use `ensure!`, `ensure_eq!`, `ensure_near!(a, b, tolerance)` and `some!(option)` instead of `assert!`. They return the
  failure, so the Teensy can report it and go on.
- The code also runs on the Teensy, so no `Vec`, `String` or `println!`. Use `heapless::Vec`.
- A test that takes `board: &mut Board` goes after `on_board:` in the list. Give it a second test that runs it on the PC
  with a fake chip, like `board_test_passes_on_a_fake_chip` in `drivers/ms5611/tests.rs`.
- A new part also has to be added to `ALL_TESTS` in `autopilot/src/lib.rs`. `cargo test` fails with a message if you
  forget.

| Fake | Stands in for | Example in |
|---|---|---|
| `FakeI2c` | the I2C bus. A closure plays the chip. | `drivers/ms4525do/tests.rs` |
| `FakeBaro`, `Chip` | a whole barometer or rangefinder | `drivers/ms5611/tests.rs`, `drivers/vl53l1x/tests.rs` |
| `FakeUart` | a serial port | `drivers/gps/tests.rs` |
| `CaptureLog` | the USB log | `services/console/tests.rs` |

## Bugs that only showed up on the board

Found between 2026-11-29 and 2026-12-06. If something similar comes back, start here.

| What happened | Why | What fixed it |
|---|---|---|
| The board crashed before USB started | RTIC already owns the peripherals, and the board setup took them again | pass `cx.device` into the board setup |
| The PC saw the USB device but got no data | the endpoints need `bus.configure()` once the device is configured | done in `platform/usb.rs` |
| Time ran 24 times too slow | the board library sets that clock to 1 MHz, not 24 MHz | the divider comes from `PERCLK_FREQUENCY` |
| Servo pulses were 17 µs too long | each edge was timed from the last one, so interrupt time added up | edges use absolute times |
| Scanning the bus upset the sensors | the scan read a byte, which uses up a sensor's packet | the scan only sends the address |
| The IMU sent a few samples, then bus errors; the rangefinder never answered | I2C timing | the same [timing](ARCHITECTURE.md#i2c-timing) as Arduino's `Wire` |
| The IMU lost its place at boot | its first packet is 276 bytes, longer than the buffer | packets are read in 28-byte pieces, and long ones are read to the end |
| The whole bus was stuck after an upload | the upload reset the Teensy in the middle of a transfer | SCL is clocked until the sensor lets go, then a STOP |
| The rangefinder hung at startup | it was read too soon after reset, and calibration waited forever | wait 5 ms, check only bit 0 of its status, give calibration 500 ms |
| The GPS went silent after a baud change and restart | the driver assumed 9600 baud, but the module keeps its speed | a restart keeps the current baud |
| The overrun count grew with every byte | `imxrt-hal` 0.6.1 mixes FIFO bits into the status | the driver reads the status register itself |
| A missing SD card froze the console for tens of seconds | both tasks had the same priority | the card gets two seconds to start, and the console runs above the SD task |
