# Breadboard wiring

Every wire on the bench setup, so it can be rebuilt on a perfboard without tracing the breadboard.
The pin numbers are the ones the firmware uses ([board.rs](../rust/firmware/src/board.rs)).

![The Teensy 4.1 in the middle, the receiver and GPS on its left, four I2C sensors on its right](wiring.svg)

## Connections

One row per net. This is also the list to check with a multimeter after rebuilding it.

| Net | Teensy pin | Connects to |
|---|---|---|
| 3.3 V | 3.3V | IMU VIN, barometer VCC, airspeed VCC, rangefinder VIN, GPS VIN |
| 5 V | VIN | receiver 5V |
| Ground | GND | GND on all six modules |
| SDA | 18 | SDA on the IMU, barometer, airspeed sensor and rangefinder |
| SCL | 19 | SCL on the same four |
| XSHUT | 32 | rangefinder XSHUT (not its GPIO1 pin) |
| GPS to Teensy | 7 (RX2) | GPS TX |
| Teensy to GPS | 8 (TX2) | GPS RX |
| Receiver to Teensy | 0 (RX1) | receiver TX |
| Teensy to receiver | 1 (TX1) | receiver RX |

The microSD card goes in the Teensy's own slot, so it needs no wires. The firmware doesn't use any other
module pin (IMU INT and RST, GPS PPS and so on).

## Power

- USB powers the Teensy, and the Teensy powers everything else.
- The five sensors run from the Teensy's 3.3 V pin. They add up to roughly 100 mA, estimated from datasheets
  and not measured. [PJRC recommends](https://www.pjrc.com/store/teensy41.html) at most 250 mA from that pin.
- The receiver needs 5 V, so it runs from VIN, which is the USB 5 V. A bench supply also works if its ground
  is joined to the Teensy's.
- **Teensy pins are 3.3 V only.** Never put 5 V on a signal wire.
- **Don't connect a second 5 V supply to VIN while USB is plugged in.** VIN and the USB 5 V are joined on the
  Teensy, so the supply would push back into the PC. Cut the pads that join them (under the board) first.

## Moving it to a perfboard

1. Solder female headers for the Teensy and the modules instead of soldering them down, so they can be reused
   on the PCB.
2. Run 3.3 V and ground as two rails. The receiver is the only part on 5 V.
3. Keep SDA and SCL short, and leave room for two pull-up resistors (2.2 to 4.7 kΩ, from SDA and SCL to
   3.3 V). The barometer misses a few readings a minute on the shared bus
   ([known problems](HANDOFF.md#known-problems)), and long wires are one possible cause. The firmware already
   turns on the Teensy's internal 22 kΩ pull-ups.
4. Check the airspeed cable with a multimeter before powering it. It's a 4-pin JST-GH cable, and if it's
   reversed, power and ground swap and the sensor can be damaged.
5. Keep the [unused pins](#pins-not-wired-yet) reachable. Servos and SPI sensors go there later.

## Checking it

**Before power, USB unplugged:** there should be no short between 3.3 V and ground, 5 V and ground, 3.3 V and
5 V, or SDA and SCL. Each net in the table should beep from end to end.

**After power:** set up the tools once ([rust/README.md](../rust/README.md#setup)), then open
`rust\tools\test_bench.bat` and press **Upload Rust flight**. With the Pocket on and a card in the slot, every
dot in the top bar should turn green. Then type `i2c scan` in the Console tab. All four sensors should answer:

```
#i2c_scan,<time>,0x28,0x29,0x4A,0x77
```

| Missing | Part | Check |
|---|---|---|
| `0x28` | airspeed | VCC and GND are the right way round on the JST cable |
| `0x29` | rangefinder | XSHUT is on pin 32 |
| `0x4A` | IMU | the address jumper is open (closed gives `0x4B`) |
| `0x77` | barometer | CSB is low (high gives `0x76`) |
| all four | | SDA and SCL aren't swapped, and 3.3 V is there |
| GPS dot | GPS | TX goes to pin 7 and RX to pin 8 |
| Radio dot | receiver | it's in MAVLink mode ([how](../rust/README.md#radio-link-mode)) |

## Pins not wired yet

| Teensy pins | For |
|---|---|
| 2, 3, 4, 5, 6, 15, 22, 23, 28, 29, 36, 37 | servo and ESC outputs 1 to 12, in that order. **Not tested yet.** The flight firmware sends pulses on 1 to 4 (pins 2, 3, 4 and 5) as soon as it boots, so [read this first](BENCH_TESTING.md#servo-outputs) and take the props off. |
| 9, 10, 11, 12, 13 | free for SPI sensors. Pin 13 is also the Teensy's LED. |
| 16, 17 | a second XR1 used as a transmitter, only for the [radio loopback test](../rust/tools/hw_tests/elrs_loopback/README.md) |
