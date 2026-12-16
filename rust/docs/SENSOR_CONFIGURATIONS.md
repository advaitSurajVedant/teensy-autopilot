# Sensor configuration and verification

Every sensor setting, what it accepts, and what has been measured on the hardware. The values below are what
the firmware allows; the [last section](#measured-on-the-hardware) says which ones have been tested.

The wiring is in [../../docs/WIRING.md](../../docs/WIRING.md). The four I2C sensors share SDA and SCL, and their
addresses are all different (0x28, 0x29, 0x4A, 0x77), so they don't clash.

## MS5611 barometer

| Parameter | Default | Supported setting | Application |
|---|---:|---|---|
| `baro.osr` | 4096 | **256, 512, 1024, 2048, 4096** | `restart baro` |
| `baro.temp_every` | 5 | 1..100 pressure conversions per temperature conversion | Live |

There is no independent barometer Hz setting. Conversion time, temperature cadence
and scheduling determine sample rate. Lower OSR is faster and noisier. The console
currently range-checks OSR as 256..4096; only the discrete values above are meaningful.
Use `set baro.osr 1024`, then `restart baro`. The sweep covers all five OSRs and
temperature cadences 1, 5, 10 and 100, then restores 4096 / 5. It checks plausible
room pressure/temperature, rate, gaps and health; the standard bench additionally
checks noise and faster sampling at lower OSR. Absolute calibration and a physical
one-metre lift are not established by stationary automatic tests.

## PA1010D GPS

| Parameter | Default | Supported setting | Application |
|---|---:|---|---|
| `gps.rate_hz` | 5 | 1..10 Hz | `restart gps` |
| `gps.baud` | 9600 | Test standard UART rates: **9600, 19200, 38400, 57600, 115200** | `restart gps` |

The console accepts integers in 9600..115200; that is not evidence the module accepts
every arbitrary baud in between. The sweep tests the five listed baud rates, and
1/2/5/10 Hz output. Use 57600 for 10 Hz to leave room for both RMC and GGA sentences.
For non-divisors of 1000 the requested period is integer `1000 / rate_hz` milliseconds.

Example: `set gps.baud 57600`, `set gps.rate_hz 10`, `restart gps`. The driver sends
the change at the current baud before switching its own UART. It takes roughly
100 ms to switch; allow a few seconds to settle. A driver restart does not reset
the physical module. The sweep restores 9600 baud and 5 Hz at its end.

NMEA reception, checksums and output rate can pass indoors without satellites.
Those results **do not verify a position fix or navigation accuracy**. The GPS
reports fix=0 / sats=0 in current indoor recordings.

## BNO085 IMU

| Parameter | Default | Supported setting | Application |
|---|---:|---|---|
| `imu.rate_hz` | 100 | 1..400 Hz requested rotation/gyro report rate | `restart imu` |
| `imu.game_rot` | 0 | 0 rotation vector; 1 game rotation vector (no magnetometer) | `restart imu` |
| `imu.timeout_ms` | 1000 | 100..10000 ms without orientation before retry | Live |

Requested rates are not verified sustainable bus rates. The sweep requests 50,
100 and 200 Hz and both rotation modes. It checks unit quaternions, actual rate,
gaps and health. Physical rotation and axis alignment require an operator.

This sensor is picky about I2C timing on the Teensy's chip
([Adafruit's list](https://learn.adafruit.com/i2c-addresses/troublesome-chips)), so the firmware uses the same
timing and pad settings as Arduino's `Wire`. A successful `set` reply only means the value was stored; check the
measured rate too.

## VL53L1X rangefinder

| Parameter | Default | Supported setting | Application |
|---|---:|---|---|
| `range.mode` | 2 | 0 short; 1 and 2 both use ULD long mode | `restart range` |
| `range.budget_ms` | 50 | **20, 33, 50, 100, 200, 500** ms | `restart range` |
| `range.period_ms` | 50 | 20..1000 ms | `restart range` |

Mode 1 is a compatibility alias for long: the ULD dependency exposes short/long,
not medium. The effective period is `max(period_ms, budget_ms)`; expected maximum
rate is approximately `1000 / effective_period_ms`. The console's continuous
budget bounds do not mean arbitrary budgets are supported by the ULD.

Example: `set range.budget_ms 100`, `set range.period_ms 100`, `restart range`
requests about 10 Hz. Startup releases XSHUT after 10 ms, waits 5 ms before probing, allows 100 ms to boot,
then at most 500 ms for calibration. A failure returns to reset and retries.

The sweep requests short/long modes and 20/50/100/200 ms budgets. A flat target
and a responsive sensor are required to verify distances and valid-range fraction.
It doesn't check distance accuracy.

## Reproduce the reports

Run only one hardware command at a time. These commands upload with three attempts,
record each configuration for eight seconds after settling, and restore defaults:

```powershell
.venv/Scripts/python.exe tools/config_sweep.py gps
.venv/Scripts/python.exe tools/config_sweep.py baro
.venv/Scripts/python.exe tools/config_sweep.py imu
.venv/Scripts/python.exe tools/config_sweep.py range
```

Pass `--no-upload` only when the matching bench firmware is already loaded. Runs
are saved under `bench_results/<device>/<timestamp>-config/`. Generate visual cards
from their actual report folders with `tools/quick_reports.py <gps-folder>
<baro-folder> <imu-folder> <range-folder> <system-folder>`. Reports include failures
and limitations; no data are substituted when a device fails.

## Measured on the hardware

| Device | Result | What was covered |
|---|---|---|
| GPS | bench 11/11, sweep 70/70 | 1, 2, 5 and 10 Hz; 9600, 19200, 38400, 57600 and 115200 baud; no checksum errors |
| Barometer | bench 17/17, sweep 64/64 | all five OSRs (about 69, 104, 139, 208 and 208 Hz from 4096 down to 256); temperature every 1, 5, 10 and 100 readings |
| IMU | bench 13/13, sweep 30/30 | 50, 100 and 200 Hz (measured 49.9, 99.9 and 199.7); both rotation modes |
| Rangefinder | sweep 42/42 | short mode at 20 and 50 ms, long mode at 50, 100 and 200 ms |
| Airspeed | bench 9/9 with the C++ driver | 50 and 20 Hz in still air |
| Everything together, Rust flight firmware | every device healthy on 2026-12-06 | the default settings |

The sweeps ran on 2026-11-30 and the airspeed bench on 2026-12-01. The barometer's rate depends on how often the
firmware polls it, so it's faster in the flight firmware (about 84 Hz) than in its own bench.

Not checked yet:

- **Rangefinder distances** against a known target. They moved between about 5 and 120 mm with the timing budget
  while nothing was moving.
- **Airspeed** with real airflow, and the **absolute pressure** of the barometer.
- **IMU axes** by turning the board.
- **PWM** with a scope. The Teensy measured its own pulses on pin 2 only.

With everything on the bus, the barometer misses about 7 readings a minute. `tools/flight_soak.py` runs the flight
firmware for a minute and fails on any new error, so use it to check a fix. Raw reports stay in `bench_results/`
on the PC that ran them; the folder names are in [AGENT_LOG.md](../AGENT_LOG.md).
