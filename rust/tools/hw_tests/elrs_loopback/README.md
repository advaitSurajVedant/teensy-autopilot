# ELRS loopback test (two XR1 Nanos)

One XR1 (**A**) is flashed as a transmitter and plugs into the Teensy like a radio
handset would. The other (**B**) stays a receiver on the autopilot's radio port. The
Teensy sends stick values to A, A sends them over the air to B, B sends them back,
and the Teensy checks they match. B's telemetry goes back to A, so one run tests both
radios in both directions.

## 1. Flash both XR1s (no WiFi, no buttons)

ESP32-C3 receivers can only run as a transmitter from **ExpressLRS 3.6.0** on (they
ship with 3.5.1), and both must run the same version and binding phrase. With both
XR1s wired as below:

```
python tools/hw_tests/elrs_loopback/flash_xr1s.py
```

It downloads ELRS 3.6.4, uploads a USB-to-serial bridge to the Teensy, reboots each
XR1 into its bootloader over its own serial pads (the same trick Betaflight
passthrough uses) and flashes A as a transmitter (RX-as-TX, full duplex) and B as a
receiver, both with the binding phrase `advait-loopback`. Then it uploads the
loopback test and waits for you to **power-cycle both XR1s** (they stay in their
bootloader until then), and prints the result.

Never power an XR1 without its antenna, A especially: it transmits.

If an XR1 doesn't answer the bootloader command (its old firmware isn't running, or
a flash failed half way): hold its BIND button while powering it on, then run
`flash_xr1s.py --only tx` (or `rx`) again with `--no-reboot-cmd`.

## 2. Wiring

| XR1 pad | A (transmitter) | B (receiver) |
|---|---|---|
| 5V | 5 V | 5 V |
| G | GND | GND |
| TX | pin 16 (RX4) | pin 0 (RX1) |
| RX | pin 17 (TX4) | pin 1 (TX1) |

5 V can come from Teensy VIN or a bench supply; with a bench supply, its ground must
also go to the Teensy's GND. Keep the two antennas about 30 cm to 1 m apart.

## 3. Run it

Stop any Codex/Gemini run that uses the board first. Then double-click `upload.bat`
(it retries the upload up to 3 times and opens the serial monitor), or:

```
cd tools/hw_tests/elrs_loopback
pio run -t upload
pio device monitor
```

It prints one line a second:

```
[ 12s] A: 3000 RC sent, 1830 bytes back (telemetry LQ 100%, -38 dBm) | B: 2210 bytes, 2987 RC, LQ 100%, RSSI -35/-35 dBm, SNR 11 | sticks 2061/2061 match
PASS: link up for 10 s, 2061/2061 stick checks matched, LQ 100%, telemetry LQ 100%.
```

and the Teensy's LED blinks fast once it has passed.

| what you see | what it means |
|---|---|
| `A says nothing` | A not wired right (pins 16/17 swapped?), no 5 V, or not flashed as TX (full duplex) |
| A answers, `B says nothing`, B's LED slow-blinking | no link: different ELRS versions or binding phrases. Rebind: power-cycle B 3 times (LED double-blinks) |
| B's LED solid, `B says nothing` | B linked but its TX pad isn't reaching pin 0 |
| `MISMATCH` lines | link up but values corrupted: tell Claude/Codex what it printed |
| LQ well below 100% at 1 m | antenna or RF problem on one of them: swap roles (below) to see which |

## 4. Swap roles (optional)

To check each XR1 in the other role, swap their wires (the one on 16/17 becomes the
transmitter) and run `flash_xr1s.py` again.

## Afterwards

Flash A back to a normal receiver (step 1 without the RX-as-TX option). The autopilot
uses its receiver in **MAVLink** mode at 460800 baud, not CRSF: set that once you have a
real transmitter ([ELRS MAVLink docs](https://www.expresslrs.org/software/mavlink/)).
To put the Rust firmware back: `pio run -e selftest -t upload` (or `-e flight`) in the
project folder.
