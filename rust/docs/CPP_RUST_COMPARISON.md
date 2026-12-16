# I2C timing, and why two sensors failed in Rust at first

On 2026-11-30 the BNO085 IMU and the VL53L1X rangefinder worked with the C++ test firmware but not with the Rust
firmware, on the same wiring. This page has what was different and what fixed it. The other bring-up bugs are in
[TESTING.md](TESTING.md#hardware-bring-up-findings).

| Device | C++ | Rust before | Rust after |
|---|---|---|---|
| BNO085 | 50, 100 and 200 Hz | bus errors, no steady stream | 50, 100 and 200 Hz, both rotation modes |
| VL53L1X | valid distances near 1.3 m | no answer after reset | passes at 5, 10, 20 and 50 Hz |
| MS5611 and GPS | not retested | worked | worked |

So the wiring and the sensors were fine. The problem was how the Rust firmware ran the bus and started the sensors.
The fixes went in together, so it isn't known how much each one mattered. What was measured afterwards is in
[SENSOR_CONFIGURATIONS.md](SENSOR_CONFIGURATIONS.md#measured-on-the-hardware).

## I2C timing

The Rust firmware uses the same settings as Arduino's `Wire` on the Teensy 4.1. The main change is the clock the bus
counts from: 24 MHz, not the 8 MHz the board support package (BSP) uses by default. The timing is in
`firmware/src/platform/i2c.rs`, and the clock and pins are set in `firmware/src/board.rs`.

| Setting | 400 kHz | 100 kHz |
|---|---:|---:|
| `CLKHI` / `CLKLO` | 26 / 28 | 55 / 59 |
| `SETHOLD` / `DATAVD` | 18 / 12 | 40 / 25 |
| `FILTSDA` and `FILTSCL` | 2 | 5 |
| Prescaler | 1 | 2 |
| `BUSIDLE` | 3600 | 3000 |

- The pin settings match `Wire` too: open drain, the internal 22 kΩ pull-ups, and hysteresis.
- If SCL is held low for about 15 ms, the transfer counts as failed.
- The FIFO settings stay at the hardware library's defaults, because it reads bytes differently from `Wire`.
- **Don't call the BSP's `board::lpi2c` after this setup.** It assumes the 8 MHz clock.

`python tools/test.py platform/i2c --board` reads the registers back on the Teensy and checks them.

## Starting the sensors

- **IMU:** changing the rotation mode turns the old report off first. Otherwise the BNO085 keeps sending both.
- **Rangefinder:** the driver waits 5 ms after reset before the first read, checks only bit 0 of the boot status
  (its library compares the whole byte), and gives calibration 500 ms.
- **Stuck bus after an upload:** an upload can reset the Teensy in the middle of a transfer, which leaves a sensor
  holding SDA low. The firmware clocks SCL up to nine times and sends a STOP to free it.
