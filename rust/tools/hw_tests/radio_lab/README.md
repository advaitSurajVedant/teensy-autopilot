# Radio lab (two XR1s, keyboard handset, messages both ways)

Normally you use this through the **test bench** (`tools/test_bench.bat`, firmware in
`../test_bench`), which runs the same radio code plus every sensor and the SD card.
This folder is the radio-only build of the same code (`../test_bench/src/radio_lab.h`),
handy if the sensor libraries ever fail to build.

The Teensy plays both ends of the ExpressLRS link:

| Teensy role | port | radio |
|---|---|---|
| handset | Serial4, pins 16 (RX4) / 17 (TX4), 400k baud | XR1 A, flashed RX-as-TX (full duplex) |
| flight controller | Serial1, pins 0 (RX1) / 1 (TX1), 420k baud | XR1 B, receiver |

Wiring is the same as the loopback test (`../elrs_loopback/README.md`).

## What you can do

- **Fly with the keyboard** (Mode 2, like the RadioMaster Pocket): W/S throttle (stays put),
  A/D yaw, arrows pitch/roll (spring back), Shift = half throw, 1-4 flip SA/SB/SC/SD,
  Space = SE (momentary), `[` `]` = S1 pot, Esc = throttle 0 + all switches off.
  The blue dot is what you send, the orange ring is what XR1 B actually delivered.
- **Watch the flight software react**: with the test bench firmware the received channels feed
  the rough V0 pipeline (pipeline.h: estimator, then the controller picked by SB). It drives no
  outputs; the Radio tab shows your sticks next to the controller's output. Its mode
  (MANUAL / STABILIZE / FAILSAFE) goes down as flight-mode telemetry.
- **Send text up** (handset -> receiver): CRSF extended frames to the FC address (0xC8);
  ELRS forwards those over the air. The FC side answers `led on|off|blink` (Teensy LED),
  `echo <text>` and `status`.
- **Send text down** (FC -> handset) as telemetry, and **ping** for exact up/down latency
  (both ends share the Teensy's clock).

ELRS sends 12 channels in its normal modes: ch1-4 at full resolution, ch5 (AUX1) as
on/off, ch6-12 at lower resolution. Text over the air is slow (tens to a few hundred
bytes/s, depending on packet rate and telemetry ratio), so short messages take a few
hundred ms; that's normal.

Serial protocol (PC <-> Teensy, one line each), if you want to script it:
`rc <12 us values>`, `up <text>`, `down <text>`, `ping`, `tx on|off`, `hello`; replies start
with `#rx`, `#link`, `#msg`, `#ping`, `#fm`, `#fc`, `#sent`, `#failsafe`.
