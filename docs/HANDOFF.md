# Handoff notes

For whoever picks this up next. Last updated 2026-12-15.

## Where it stands

Everything is on a breadboard and works together. The Rust flight firmware reads every sensor, gets the sticks
from a RadioMaster Pocket, runs the control loop at 100 Hz and logs to the SD card. It has never flown, and
nothing has been connected to the servo outputs.

| Part | On the breadboard |
|---|---|
| BNO085 IMU | 100 Hz |
| MS5611 barometer | about 84 Hz, with a few missed readings a minute ([below](#known-problems)) |
| MS4525DO airspeed | 50 Hz. Zeroed in still air, not calibrated |
| VL53L1X rangefinder | 20 Hz. Distances not checked against a ruler |
| PA1010D GPS | 5 Hz. Gets a fix outdoors, none indoors |
| XR1 receiver and Pocket | about 190 MAVLink messages a second. Channels 1 to 8 come through: both sticks and switches SA to SD |
| SD card | logs about 16 kB/s, slowest write about 60 ms |
| Servo outputs | hold the right values while disarmed (throttle 1000 µs, surfaces 1500 µs). Pulse timing only checked on pin 2, by the Teensy itself |
| Unit tests | 141 in Rust and 35 in C++, all passing |
| V0 power board | KiCad schematic drawn, not verified. No PCB layout yet |

Rates are from the flight firmware on 2026-12-06.

## What's left

1. **Move the breadboard to a perfboard.** [WIRING.md](WIRING.md) has the schematic, every connection and how
   to check it.
2. **Verify the KiCad schematic, then lay out the PCB.** Open questions:
   - Is the 3.3 V LDO needed? All five sensors run fine from the Teensy's own 3.3 V pin.
   - Should the buck converter be tested on the bench before the board is ordered?
   - Do the ESCs and servos run straight from the battery, or from a step-down on the board?
3. **Test the servo outputs** with a scope, then with one servo. Props off.
4. **Tune the Stabilize gains.** The ones in the code are placeholders.
5. **Check accuracy:** rangefinder against a known distance, airspeed against known airflow, IMU axes by
   turning the board.
6. **Make SD logging faster.** It writes one 512-byte block at a time. Multi-block writes are the next step.

## Known problems

- **The barometer misses about 7 readings a minute** when all the sensors share the bus, and none when it runs
  alone (measured 2026-11-30). It keeps running at about 84 Hz. Next things to try: 100 kHz instead of 400 kHz
  (`set i2c.hz 100000`, `save`, then reboot with the SD card in), shorter wires, external pull-ups, and a logic
  analyzer on SDA and SCL.
- **Teensy uploads often fail on the first try.** The tools retry three times on their own. If it keeps
  waiting, press the button on the Teensy.
- **The radio has two modes.** The Rust firmware needs the Pocket and receiver in MAVLink mode, and the C++ test
  bench firmware needs them in normal (CRSF) mode. If a firmware shows no sticks, it's probably in the other one:
  [how to switch](../rust/README.md#radio-link-mode).
- **The two XR1s are not the same.** B is the receiver on pins 0 and 1. A is flashed as a transmitter for the
  loopback test, so [flash it back](../rust/tools/hw_tests/elrs_loopback/README.md#afterwards) before using it
  as a receiver.

The bugs that took the longest to find, and why they happened, are in
[TESTING.md](../rust/docs/TESTING.md#hardware-bring-up-findings).

## Where everything is

| What | Where |
|---|---|
| Code and docs | this repository, branch `main` |
| Board slides, KiCad schematic, weekly updates, demo video | the TeensyPilot site on Teams: `Autopilot_V0_overview.pptx` (slides 10 to 32) and the `V0_board_KiCad_schematic` folder |
| Every test run, failure and fix by date | [rust/AGENT_LOG.md](../rust/AGENT_LOG.md) and [cpp/AGENT_LOG.md](../cpp/AGENT_LOG.md) |
