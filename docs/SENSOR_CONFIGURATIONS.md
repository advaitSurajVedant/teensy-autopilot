# Sensor configuration and verification

**Update:** C++ on the same wiring now streams IMU and range data. Prior Rust failures below are historical; offline fixes await hardware verification. See [comparison and next tests](CPP_RUST_COMPARISON.md).

This is the firmware's configuration contract, not a claim that every value has
passed on hardware. Per-run `report.json`, `report.md`, CSVs and `session.log` in
`bench_results/<device>/` record what was actually measured. Individual visual
cards are generated in `bench_results/reports/20261130/`.

## Wiring on this breadboard

| Device | Power | Signal wiring |
|---|---|---|
| MS5611 | 3.3 V, common GND | SDA 18, SCL 19, address 0x77 |
| BNO085 | 3.3 V, common GND | SDA 18 / blue QT wire, SCL 19 / yellow, address 0x4A |
| VL53L1X | VIN 3.3 V, common GND | SDA 18, SCL 19, XSHUT 32 (not GPIO1), address 0x29 |
| PA1010D GPS | VIN 3.3 V, common GND | Module TX -> Teensy 7 (RX2), module RX -> Teensy 8 (TX2) |

The I2C devices share SDA/SCL. Their different addresses prevent an address clash.
The future radio is reserved for Serial1, pins 0 RX / 1 TX. Airspeed and radio are
absent; their failures are expected, not waived in test reports.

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

The earlier Rust firmware had I2C arbitration failures despite answering at 0x4A. Packet
draining is fixed, but 100/400 kHz experiments did not establish reliable streaming.
[Adafruit lists BNO085 I2C timing problems on i.MX RT10xx](https://learn.adafruit.com/i2c-addresses/troublesome-chips).
Do not interpret a successful `set` reply as working sensor configuration.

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
The earlier Rust firmware failed initialization; C++ now produces distances on the same wiring. Rust settings remain hardware-unverified after the offline fixes.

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

## Historical Rust measured coverage on 2026-11-30 (before offline fixes)

| Device | Result | Measured configuration coverage | Evidence folder under bench_results/ |
|---|---|---|---|
| GPS | PASS 70/70 | 1/2/5/10 Hz; 9600/19200/38400/57600/115200 baud; defaults restored | gps/20261130-113456-config |
| Barometer | PASS 64/64 | OSR 4096/2048/1024/512/256: ~69/104/139/208/208 Hz; temperature cadence 1/10/100: ~42/76/83 Hz | baro/20261130-113750-config |
| IMU | FAIL | 50/100/200 Hz and both rotation modes; no sustained stream (only four samples in one phase) | imu/20261130-114332-config |
| Rangefinder | FAIL | Short/long modes and 20/50/100/200 ms budgets; zero samples | range/20261130-114032-config |
| Integrated flight | FAIL overall | GPS 5 Hz and baro ~90 Hz healthy; IMU/range unresolved, airspeed/radio absent; throttle 1000 us | system/20261130-113133 |

The barometer rate is scheduler-dependent (its isolated bench polls less often than
flight). These rates characterize this firmware/setup, not the sensor's maximum
specification. Changing OSR produced pressure offsets as well as noise differences;
no reference instrument was used to establish absolute pressure accuracy.

Range reset diagnosis: with GPIO input readback enabled, Teensy pin 32 physically
tracks requested low/high. The sensor still NACKs 0x29. Check continuity and power
at the sensor end; the firmware's reset output itself has been observed working.

Core checks: 111 PC tests, 85 on-board logic cases, all clock checks and actual
pin-2 PWM pad timing pass. PWM readback explicitly enables the pad input; it no
longer relies solely on the GPIO output latch. This is not an external oscilloscope
measurement and does not verify all twelve outputs or attached actuators.
