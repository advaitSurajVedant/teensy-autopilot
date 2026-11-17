# Bench testing: one peripheral at a time

Goal: before anything flies, every peripheral has a saved report showing it talks to
the Teensy, gives plausible data at the configured rate, and reacts correctly when its
configuration changes. Later, `system` runs everything together.

## Setup

```sh
pip install platformio pyserial      # plus rustup: https://rustup.rs
python tools/bench.py list
```

Plug in **only** the peripheral under test (plus power). Each bench firmware runs that one
driver in a single RTIC task and nothing else, so a failure points at that device or its wiring.

## Running a test

```sh
python tools/bench.py run baro          # uploads bench_baro, then runs the plan
python tools/bench.py run baro --auto   # skip the steps that need you (e.g. "raise the board")
python tools/bench.py run baro --no-upload --port COM7
```

A plan records a baseline, changes the device's configuration over the console
(e.g. `set baro.osr 256`, `restart baro`), records again and checks that the data
changed the expected way (faster sampling, more noise). Some steps ask you to do
something physical (blow into the pitot, rotate the board).

Output in `bench_results/<device>/<date-time>/`:

| File | Contents |
|---|---|
| `report.md` | PASS/FAIL, firmware version (git describe), git commit, configuration at start, every config change, every check with measured value and limit |
| `report.json` | the same, machine-readable |
| `session.log` | every line the board sent, your commands, phase markers |
| `<stream>.csv` | data per stream with a `phase` column, ready for plotting |

`python tools/bench.py check bench_results/baro/<run>` re-runs the checks on a saved
session (e.g. after you tighten limits).

## What each plan proves

| Device | Firmware | Plan |
|---|---|---|
| baro | bench_baro | pressure 70-110 kPa, rate 40-150 Hz, noise < 8 Pa at OSR 4096; OSR 256 samples faster and is noisier; optional: lifting the board changes pressure |
| imu | bench_imu | 100 Hz, unit quaternion, gyro ≈ 0 at rest; `imu.rate_hz 50` gives 50 Hz; optional: rotating shows on gz |
| airspeed | bench_airspeed | 50 Hz, zeroed |Δp| < 15 Pa at rest; `air.period_ms 50` gives 20 Hz; optional: blowing gives > 3 m/s |
| range | bench_range | 20 Hz, ≥ 80 % valid, target at ~30 cm reads 150-600 mm; 100 ms budget gives 10 Hz |
| gps | bench_gps | 5 Hz NMEA output, < 2 % checksum errors; `gps.rate_hz 1` gives 1 Hz. A fix is reported but not required indoors |
| radio | bench_radio | RC frames and MAVLink traffic arrive, telemetry goes out; optional: sticks sweep their range. Needs the transmitter on |
| sd | bench_sd | 1 MiB write/read/verify, speeds; logging at 200 and 2000 lines/s with no errors |
| pwm | bench_pwm | all 12 channels hold 1500 µs, sweep works, disarm turns outputs off. No loopback capture yet on this branch: check the pulse with a scope or servo tester |
| system | flight | all sensors healthy at their rates, state machine reaches `disarmed`, throttle stays at its disarmed value |

The limits are deliberately loose, to show the device works. Tighten them in
`tools/bench_plans.py` once you have numbers from your own hardware.

## Manual experiments

```sh
python tools/bench.py monitor
> params baro.
> phase osr_512            # tags the following data in the CSVs
> set baro.osr 512
> restart baro
> quit
```

Everything is recorded in `bench_results/monitor/<date-time>/` the same way.

## Without a board

A host simulation of `bench_baro` (real console, driver and health code, simulated chip)
runs behind a pseudo-terminal (Linux/macOS), so you can try the tool end to end:

```sh
python tools/sim_pty.py cargo run -q -p autopilot --example sim_bench_baro   # prints /dev/pts/N
python tools/bench.py run baro --no-upload --auto --port /dev/pts/N
```

## Console commands (every firmware)

```
help  hello  schema  status  params [prefix]  get <name>  set <name> <value>
restart <device|all>  log on|off
bench_sd:   sdtest
bench_pwm:  arm  disarm  pwm <ch|all> <us|off>  sweep <ch|all>
flight:     save  state  arm/disarm (only with sys.console_arm 1)
```
