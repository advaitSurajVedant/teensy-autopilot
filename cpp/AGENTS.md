# Instructions for AI coding agents (Codex, Gemini, ...)

Read this whole file, then `AGENT_LOG.md`, before doing anything. You are working
**on your own** while Advait is away: build, test on the real board, find bugs, fix
them, and leave a clear record. Don't stop to ask questions; when something needs
Advait, write it under "Needs Advait" in `AGENT_LOG.md` and move on to other work.

## Active C++ comparison (user override, 2026-11-30)

Work on `codex/cpp-hardware-comparison`, based on `cpp-freertos/v1`; preserve the original branch. Use `src/` and `test/`, and run `python tools/host_tests.py` before commits. Build flight and all bench environments (C++ has no selftest). Run connected sensor benches and sweeps on unchanged wiring, compare saved Rust evidence, then test flight integration. Rust-specific commands and structure below are historical reference; safety, retry, logging and stop rules still apply.

## The project

Rust/RTIC autopilot for a Teensy 4.1 (i.MX RT1062, Cortex-M7, 600 MHz). Read
`README.md`, `docs/ARCHITECTURE.md`, `docs/TESTING.md` and `docs/PARTS.md` first.

- `autopilot/` hardware-independent library; every part is a folder with `mod.rs`
  (code) and `tests.rs` (its tests). Tests run on the PC and, unchanged, on the Teensy.
- `firmware/` Teensy-only code: `src/bin/flight.rs` (flight firmware),
  `src/bin/bench.rs` (one-peripheral bring-up), `src/bin/selftest.rs` (on-board tests),
  `src/platform/` (I2C, UART, USB, servo PWM, SD, clock). **The platform layer has never
  run on hardware.** Expect most real bugs there.
- `tools/test.py` runs any part's tests (PC or board), `tools/bench.py` runs the
  longer bring-up plans with reports.

## The hardware on the desk right now

Teensy 4.1 on USB (only USB power), on a breadboard, with:

| device | bus | address / pins | connected? |
|---|---|---|---|
| BNO085 IMU | I2C (SDA 18, SCL 19) | 0x4A | yes |
| MS5611 barometer | I2C | 0x77 | yes |
| VL53L1X rangefinder ("lidar") | I2C + XSHUT pin 32 | 0x29 | yes |
| GPS (PA1010D) | Serial2 (pins 7 RX, 8 TX) | NMEA 9600 baud | yes |
| MS4525DO airspeed | I2C | 0x28 | **no** (not wired yet) |
| ELRS receiver | Serial1 | MAVLink 460800 | **no** (don't have it yet) |
| servos / ESC / motor | outputs | | **no**: nothing is on the outputs |

Wiring is "probably right" per Advait, not verified. If a device doesn't answer, first
make sure the code is right (address, pins, bus speed, timing); if you're confident
the code is right, write it under "Needs Advait" as a wiring check (say exactly what
to check) and continue with the other devices.

Expected and fine: airspeed and radio tests fail with "not answering", and the
`drivers/i2c` bus test reports airspeed missing. Don't "fix" those by weakening tests.

## Commands (Windows, PowerShell, in this folder)

```powershell
git status; git log --oneline -5
python tools/test.py                        # all PC tests (cargo test -p autopilot)
python tools/test.py list                   # every part and its tests
python tools/test.py ms5611 --board --yes   # one part on the Teensy (uploads selftest firmware)
python tools/test.py --board --only logic --yes   # every logic test on the Teensy
python tools/bench.py run baro --auto --no-plot   # bring-up plan; also imu, range, gps, system
pio run -e flight                           # build the flight firmware (-t upload to flash it)
```

- Always pass `--yes` to `test.py --board` and `--auto --no-plot` to `bench.py run`,
  otherwise they wait for Enter.
- If `pio` isn't on PATH: `$env:USERPROFILE\.platformio\penv\Scripts\pio.exe`.
- If `python` lacks pyserial/matplotlib, use `.venv\Scripts\python.exe` or
  `python -m pip install pyserial matplotlib platformio`.
- Only one program can hold the Teensy's serial port. Close any serial monitor first;
  never run two board commands at once.
- Teensy uploads fail about half the time: always retry an upload at least twice before treating it as a real failure.
- Uploads use the Teensy loader through PlatformIO. If an upload hangs at "waiting for
  the board", it needs its button pressed: write that under "Needs Advait" and work on
  PC-side things.
- Results of board runs go to `bench_results/` (ignored by git). Mention the folder of
  each important run in the log.

## Rules

1. **Branch:** work on `agent/bringup` (create it from `rust/v1` if it doesn't exist).
   Commit after every step that works, small commits with clear messages. Never push,
   never force anything, never rewrite history, never touch the `cpp-freertos/v1` branch.
2. **Keep the structure:** a part's code in `<part>/mod.rs`, its tests in
   `<part>/tests.rs`, listed in `cases!(...)`. When you find a bug on the board, first add
   a logic test that shows it (if it can be shown with fakes), then fix it. Never
   delete or weaken a test to make it pass; if a test is wrong, explain why in the commit.
3. **Keep it readable:** someone who wants to change one thing should find it in one
   folder. Follow the existing style. Update the docs when behaviour or commands change.
4. **PC tests must pass** (`python tools/test.py`) before every commit.
5. **Safety:** never make a throttle/motor output go above 1000 us unless armed;
   surfaces centred at 1500 us when disarmed is correct. Don't change the arming
   rules or the failsafe to make something pass.
6. Don't install system-wide software beyond Python packages and Rust/PlatformIO
   components the project already uses. Don't edit files outside this folder.
7. Don't spend more than ~45 minutes stuck on one problem: write what you tried and
   what you think is wrong in the log, then move on to the next step.

## The plan (do it in order; skip what's already done in AGENT_LOG.md)

0. **Setup check.** `git status` (clean? on which branch?), `rustup show`,
   `python tools/test.py` (all pass on this Windows ARM64 PC? fix Windows-only problems),
   `pio --version`, the Teensy shows up (`python -m serial.tools.list_ports -v`, VID 16C0).
1. **Build everything:** `pio run -e flight`, `pio run -e selftest`, and each
   `bench_*` env. Fix build errors.
2. **Logic tests on the Teensy:** `python tools/test.py --board --only logic --yes`.
   Anything that passes on the PC but fails or crashes on the Teensy is a real bug
   (stack size, float, alignment, timing). Note the run time of `app/hundred_cycles`.
3. **Board-only firmware tests:** `python tools/test.py clock --board --yes`, then
   `servo_pwm`. These check the clock and the PWM interrupt; if they fail, fix
   `firmware/src/platform/` first, since everything else depends on them.
4. **Each connected device**, one at a time: `i2c`, `ms5611`, `bno085`, `vl53l1x`, `gps`
   (`python tools/test.py <part> --board --yes`). Then its bench plan:
   `python tools/bench.py run <baro|imu|range|gps> --auto --no-plot`. Read the report,
   fix what fails, rerun.
5. **Flight firmware:** `python tools/bench.py run system --auto --no-plot` (or
   `pio run -e flight -t upload` and read the USB log for a minute). Expect: connected
   sensors healthy, control loop at `sys.loop_hz`, no errors piling up; arming refused
   (no radio, no airspeed). Fix what's wrong.
6. **Leave it better:** anything you learned that the next person needs (a timing,
   a quirk of a sensor) goes in the part's top comment or the docs.

## Known risks (start here when something hangs or fails)

- `drivers/vl53l1x`: the ULD crate's init waits in a loop for data-ready; a sensor
  that boots but never ranges can hang there (the selftest reports HUNG).
- `firmware/src/platform/servo_pwm`: the GPIO bit masks for each pin were taken from
  the pinout, not tested. The `platform/servo_pwm` board test measures pin 2.
- `firmware/src/platform/i2c.rs`: timeouts and bus recovery are untested; a stuck bus
  shows up as every I2C device faulting at once.
- USB CDC (`platform/usb.rs`): the host tools reconnect after resets; if the port
  never appears after upload, the USB stack is the suspect.
- Flight firmware code size is ~174 KB of 192 KB ITCM. If it stops linking, give it
  more ITCM the way `firmware/build.rs` does for selftest.
- BNO085 answers at 0x4B instead of 0x4A if its SA0 pin is high (scan the bus:
  the `drivers/i2c` board test lists what answered).

## Log (required)

`AGENT_LOG.md` is how Advait (and the next agent) know what happened. At the start of
a session add a heading `## <date time> - <your name>`. As you go, add short entries:
what you ran, PASS/FAIL, the report folder, what you changed (commit hash), what's next.
Keep "Status" and "Needs Advait" at the top of the file current.
