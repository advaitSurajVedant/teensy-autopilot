# Handoff notes

For whoever picks this up next. Last updated 2026-12-16.

## Where it stands

Everything is on a breadboard and works together, **disarmed**. The Rust flight firmware reads every sensor, gets the
sticks from a RadioMaster Pocket, runs the control loop at 100 Hz and logs to the SD card.

| Part | State |
|---|---|
| BNO085 IMU | Works, 100 Hz. Which way its axes point hasn't been checked. |
| MS5611 barometer | Works, about 84 Hz, with a few missed readings a minute ([below](#known-problems)) |
| MS4525DO airspeed | Works, 50 Hz. Zeroed in still air, not calibrated. |
| VL53L1X rangefinder | Works, 20 Hz. Distances not checked against a ruler. |
| PA1010D GPS | Works, 5 Hz. Gets a fix outdoors, none indoors. |
| XR1 receiver and Pocket | Works, about 190 messages a second. Both sticks and switches SA to SD come through (channels 1 to 8). |
| SD card | Works, about 16 kB/s, slowest write about 60 ms |
| **Servo and ESC outputs** | **Not tested.** Nothing has ever been connected to them. The Teensy timed its own pulse on pin 2, that's all. |
| **Arming, manual, stabilize, failsafe** | **Only in the unit tests.** The flight firmware hasn't been armed on the board. |
| **Control gains** | **Placeholders.** Nobody has tuned them. |
| **Flight** | **Never flown.** |
| PCB | Will probably use another student's design. If its pins don't match [WIRING.md](WIRING.md), change them in `rust/firmware/src/board.rs`. |

## What's left

1. **Move the breadboard to a perfboard.** [WIRING.md](WIRING.md) has the schematic, every connection and how to
   check it.
2. **Test the servo outputs**, first with a scope, then with one servo, then with an ESC. Props off.
   [The steps](BENCH_TESTING.md#servo-outputs).
3. **Arm it on the bench** with the Pocket, props off. Try the mode switch, then turn the Pocket off and check that
   it goes to failsafe. The arm switch logic was changed on 2026-12-16 and has only run in the unit tests.
4. **Check the directions** by turning the board by hand ([what to expect](CONTROL.md#directions-not-checked-yet)).
   Pitch and heading are probably wrong in a ground station.
5. **Tune the stabilize gains.**
6. **Check accuracy:** the rangefinder against a ruler, the airspeed against known airflow.
7. **Faster SD writes**, if you want to log more. The Rust driver writes one 512-byte block at a time.

## Known problems

- **The barometer misses about 7 readings a minute** when all the sensors share the bus, and none on its own. It keeps
  running. Things to try: shorter wires, external pull-ups, 100 kHz instead of 400 kHz (`set i2c.hz 100000`, `save`,
  then reboot with the card in), and a logic analyzer on SDA and SCL. `rust/tools/flight_soak.py` counts the errors
  over a minute.
- **The Rust flight firmware is close to its code size limit:** 189 KB of the 192 KB set aside for code. The Teensy
  itself has plenty of memory left, so if a new feature doesn't fit,
  [raise the limit](../rust/docs/ARCHITECTURE.md#memory). It's one line.
- **Teensy uploads often fail on the first try.** The tools try three times. If it keeps waiting, press the button on
  the Teensy.
- **The radio has two modes.** The Rust firmware needs the Pocket and receiver in MAVLink mode, and the C++ test bench
  needs them in normal (CRSF) mode. If a firmware shows no sticks, it's probably in the other one:
  [how to switch](../rust/README.md#radio-link-mode).
- **The two XR1s are not the same.** B is the receiver on pins 0 and 1. A is flashed as a transmitter for the loopback
  test, so [flash it back](../rust/tools/hw_tests/elrs_loopback/README.md#afterwards) before using it as a receiver.

The bugs that took the longest to find, and why they happened, are in
[TESTING.md](../rust/docs/TESTING.md#bugs-that-only-showed-up-on-the-board).

## Where everything is

| What | Where |
|---|---|
| Code and docs | this repository, branch `main` |
| Slides (`Autopilot_V0_overview.pptx`), weekly updates, demo video | the TeensyPilot site on Teams |
| The log of every test run, by date | in an earlier commit: [Rust](https://github.com/advaitSurajVedant/teensy-autopilot/blob/c1f0f7553f3151729e3d91acdc59ea93ff8c5171/rust/AGENT_LOG.md), [C++](https://github.com/advaitSurajVedant/teensy-autopilot/blob/c1f0f7553f3151729e3d91acdc59ea93ff8c5171/cpp/AGENT_LOG.md) |
