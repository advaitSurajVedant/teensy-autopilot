# Drivers

How each device is read, what makes it recover, and what to know before changing its driver. The wiring is in
[WIRING.md](WIRING.md), the settings are in [PARAMETERS.md](PARAMETERS.md#sensors).

The drivers are in `rust/autopilot/src/drivers/` and `cpp/src/drivers/`, one folder per device.

## Health

Every device has a state, logged once a second in the `health` stream. The control loop only uses a device that is
`ok`.

| State | Meaning |
|---|---|
| `starting` | no good sample yet |
| `ok` | a good sample arrived recently |
| `stale` | nothing for too long: 100 ms (IMU), 200 ms (barometer, airspeed), 500 ms (rangefinder), 1.5 s (radio), 2 s (GPS) |
| `fault` | it didn't start, or it failed several times in a row |

A sensor that was unplugged comes back by itself once it's plugged in again. `restart <device>` on the console starts
it from scratch. On the bus, `i2c scan` lists the addresses that answer (Rust).

## BNO085 IMU

I2C address 0x4A, or 0x4B with the address jumper closed. It fuses its own gyro, accelerometer and magnetometer and
reports a quaternion plus the gyro rates.

- Rust talks to it directly (its protocol is called SHTP). C++ uses Adafruit's library.
- It's started again if no data comes for `imu.timeout_ms`, or if it resets itself.
- Starting takes about 300 ms. In C++ the other three I2C sensors wait meanwhile.
- **It's picky about I2C timing.** It only streams reliably with the same timing as Arduino's `Wire`
  ([details](../rust/docs/ARCHITECTURE.md#i2c-timing)).
- Which way the axes point hasn't been checked ([directions](CONTROL.md#directions-not-checked-yet)).

## MS5611 barometer

I2C address 0x77, or 0x76 with CSB high. The driver reads the factory calibration once, checks its CRC, and then
alternates between starting a conversion and reading it.

- There's no rate setting. The rate follows from `baro.osr`, and from how often the bus gets to it: about 84 Hz with
  the defaults.
- One failed reading is repeated. After five in a row the chip is reset.
- With all four sensors on the bus it misses about 7 readings a minute ([known problem](HANDOFF.md#known-problems)).

## MS4525DO airspeed

I2C address 0x28. Airspeed is `sqrt(2 * pressure / air.density)`.

- **It measures its zero from the first 50 readings, so keep air off the pitot tube for the first second.**
  `restart airspeed` does it again. To use a fixed offset instead, set `air.zero_pa`.
- The defaults are for a ±1 psi sensor with output type A. The exact part on the breadboard isn't known: if the
  pressure looks wrong by a constant factor, check its label against `air.range_psi` and `air.type`.
- If blowing into the front tube gives a negative pressure, the tubes are swapped. Set `air.reverse 1`.

## VL53L1X rangefinder

I2C address 0x29. XSHUT is on pin 32, and the driver holds the sensor in reset with it before every start.

- Readings with a status other than 0 are logged but don't count as good, so with nothing in range it goes stale.
- If no measurement comes for a second, it's reset and started again.
- The distances haven't been checked against a ruler.

## PA1010D GPS

Serial2, NMEA text at 9600 baud. The driver turns off every sentence except RMC and GGA and sets the rate.

- The module forgets its settings when it loses power. If nothing readable comes for 3 s, the driver tries the other
  baud rate (9600 or `gps.baud`) and sends the settings again.
- Samples come without a fix too. `fix` in the log says whether the position is real.

## ELRS receiver

Serial1, MAVLink at 460800 baud. The receiver and the transmitter both have to be in
[MAVLink mode](../rust/README.md#radio-link-mode).

| We read | What it does |
|---|---|
| `RC_CHANNELS_OVERRIDE` | the sticks and switches, channels 1 to 8 |
| `RADIO_STATUS` | signal strength, for the log |
| `HEARTBEAT` | shows that a ground station is there |
| `PARAM_REQUEST_LIST`, `PARAM_REQUEST_READ`, `PARAM_SET` | lists, reads and changes parameters |
| `COMMAND_LONG` 400 | asks to arm or disarm. The [arming rules](CONTROL.md#arming-modes-and-failsafe) can still refuse. |

| We send | How often |
|---|---|
| `HEARTBEAT`, `SYS_STATUS` | 1 Hz |
| `ATTITUDE`, `GLOBAL_POSITION_INT`, `VFR_HUD`, `GPS_RAW_INT` | the `tel.` [parameters](PARAMETERS.md#radio) |
| `PARAM_VALUE`, `COMMAND_ACK` | when asked |

- If the four stick channels aren't between 800 and 2200 µs, the message is ignored.
- A message that doesn't fit in the send buffer is dropped and counted in `tx_drops`. Sending never waits.
- Rust has its own small MAVLink encoder and parser, tested against frames from the official C library. It ignores
  signed messages, because there is no key to check them with.
- It hasn't been tried with a ground station program like QGroundControl.

## microSD card

The Teensy's own slot, with 4-bit SDIO. Rust needs a FAT16 or FAT32 card. **An exFAT card (most cards over 32 GB)
won't work until it's reformatted.**

- Type `sd stop` before taking the card out, and `sd start` after putting one in (Rust). `sd verify` reads the closed
  file back and checks it.
- Rust writes one 512-byte block at a time. That's fast enough for the log (about 16 kB/s), but the slowest write
  takes about 60 ms. It has the lowest priority, so nothing else waits for it.
- `rust/firmware/src/platform/sd_spi.rs` is an older, slower driver, kept for comparing. After running it, unplug the
  Teensy once: the card stays in SPI mode until it loses power.

## Servo outputs

Not tested with a servo, an ESC or a scope. See [CONTROL.md](CONTROL.md#servo-outputs).

Rust makes the pulses with a timer interrupt, so any pin works. C++ uses the Teensy's PWM hardware.
