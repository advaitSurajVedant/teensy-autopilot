# Testing two XR1 radios against each other

One XR1 (**A**) is flashed as a transmitter and connects to the Teensy the way a handset would. The other (**B**) stays
a receiver. The Teensy sends stick values to A, A sends them to B over the air, B gives them back, and the Teensy
checks that they match. B's telemetry goes back to A, so one run tests both radios in both directions.

It passed on 2026-12-01, with 1268 of 1268 stick checks matching.

**Never power an XR1 without its antenna.** A transmits.

## Wiring

| XR1 pad | A (transmitter) | B (receiver) |
|---|---|---|
| 5V | 5 V | 5 V |
| G | GND | GND |
| TX | pin 16 (RX4) | pin 0 (RX1) |
| RX | pin 17 (TX4) | pin 1 (TX1) |

The 5 V can come from the Teensy's VIN or from a bench supply. With a bench supply, join its ground to the Teensy's.
Keep the antennas 30 cm to 1 m apart.

## Flash them and run the test

From `rust/`, after the [setup](../../../README.md#setup):

```sh
python tools/hw_tests/elrs_loopback/flash_xr1s.py
```

It downloads ExpressLRS 3.6.4, flashes A as a transmitter and B as a receiver through the Teensy, and uploads the test.
Both get the binding phrase `advait-loopback`. When it asks, **turn both XR1s off and on again**. Then it prints the
result:

```
PASS: link up for 10 s, 2061/2061 stick checks matched, LQ 100%, telemetry LQ 100%.
```

The LED on the Teensy blinks fast once it has passed.

- To run the test again without flashing: `flash_xr1s.py --test-only`, or double-click `upload.bat`.
- If an XR1 doesn't answer: hold its BIND button while you power it on, then run `flash_xr1s.py --only tx
  --no-reboot-cmd` (or `rx`).
- To test each XR1 in the other role, swap their wires and run `flash_xr1s.py` again.

| What you see | What it means |
|---|---|
| `A says nothing` | A isn't wired right (pins 16 and 17 swapped?), has no 5 V, or isn't flashed as a transmitter |
| A answers, `B says nothing`, B's LED blinks slowly | no link: different ELRS versions or binding phrases. To bind again, power-cycle B three times (the LED blinks twice). |
| B's LED is solid, `B says nothing` | B has a link, but its TX pad doesn't reach pin 0 |
| `MISMATCH` lines | there's a link, but the values arrive wrong |
| LQ well below 100% at 1 m | an antenna or radio problem. Swap the roles to see which XR1 it is. |

## Afterwards

To use A as a normal receiver again, put it on pins 0 and 1 in B's place and run `flash_xr1s.py --only rx`. This way
back hasn't been tried yet.

Flashing sets the receiver to CRSF, so [switch it to MAVLink](../../../README.md#radio-link-mode) before using the Rust
firmware. Put the flight firmware back with **Upload Rust flight** in the dashboard.
