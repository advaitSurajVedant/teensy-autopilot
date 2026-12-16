# Bench testing: one peripheral at a time

Quick checks of one part (seconds, pass/fail): `python tools/test.py <part> --board`,
see [TESTING.md](TESTING.md). This page is the long version: one peripheral at a time,
with phases, config changes, live plots and a report you can keep.

Goal: before anything flies, every peripheral has a saved report showing it talks to
the Teensy, gives plausible data at the configured rate, and reacts correctly when its
configuration changes. Later, `system` runs everything together.

## Setup

```sh
pip install pyserial matplotlib platformio
# plus rustup (https://rustup.rs)
python tools/bench.py list          # every test and its wiring
```

With uv (no project file needed):

```sh
uv run --with pyserial --with matplotlib --with platformio python tools/bench.py run baro
```

Plug in **only** the peripheral under test (plus power). Each bench firmware runs that one
driver and nothing else, so a failure points at that device or its wiring.

## Running a test

```sh
python tools/bench.py run baro          # wiring steps, upload, then the guided test
python tools/bench.py run baro --auto   # skip the steps that need you (e.g. "raise the board")
python tools/bench.py run baro --no-upload --port COM3
```

What happens:

1. The terminal lists the wiring for that device. Press Enter once it's wired.
2. The firmware is built and uploaded.
3. A window opens with **live graphs** of the device's data, its latest values, its health
   and measured rate, and a banner telling you what to do right now:
   - green **RECORDING 'phase' (n s)**: data is being checked; do what the banner says
     (usually: don't touch anything) until the countdown ends
   - orange **DO THIS**: do it, then press Enter in the terminal
   - blue **Configuring**: the tool is changing a setting (e.g. `set baro.osr 256`); the
     graphs show the effect live
4. At the end the terminal prints PASS/FAIL and where the report is.

Close the graph window any time; the test keeps going in text mode. `--no-plot` skips it.

Output in `bench_results/<device>/<date-time>/`:

| File | Contents |
|---|---|
| `report.md` | PASS/FAIL, wiring used, firmware version, git commit, configuration at start, every config change, every check with measured value and limit, what to check if something failed |
| `plots.png` | the whole run graphed, each phase shaded and labelled |
| `live_view.png` | the live window as it was at the end |
| `report.json` | the same as report.md, machine-readable |
| `session.log` | every line the board sent, your commands, phase markers |
| `<stream>.csv` | data per stream with a `phase` column, ready for plotting |

`python tools/bench.py check bench_results/baro/<run>` re-runs the checks on a saved
session (e.g. after you tighten limits).

### How rates are checked

The rate comes from the board's own timestamps (`t_ms`), not from when the PC received
the data. Intervals much longer than usual are counted as **data gaps** and left out of
the rate, so a USB hiccup shows up as "data gaps: 1" instead of a wrong rate. Each rate
check also notes what the board itself measured ("board says 100 Hz", from the health
lines). If the two disagree, data is getting lost between the board and the PC: close
any other serial monitor (Arduino IDE, PlatformIO monitor) on that port.

Data right after a config change or `restart` (the "settle" time) isn't checked, so a
restarting device doesn't drag the numbers down.

### I2C devices

The I2C bench firmwares run the driver through the same I2C manager as the flight
firmware, so they also log an `i2c` line every second: transactions, errors, worst poll
time and bus load for that device. `i2c scan` on the console lists every address that
answers, the quickest "is it wired?" check:

```
> i2c scan
#i2c_scan,5012345,0x77
```

Times in the logs are µs since boot (`t_us`); the CSVs convert them to `t_ms`.

## What each plan proves

| Device | Firmware | Plan |
|---|---|---|
| baro | bench_baro | pressure 70-110 kPa, rate 40-150 Hz, noise < 8 Pa at OSR 4096; OSR 256 samples faster and is noisier; optional: lifting the board changes pressure |
| imu | bench_imu | 100 Hz, unit quaternion, gyro ≈ 0 at rest; `imu.rate_hz 50` gives 50 Hz; optional: rotating shows on gz |
| airspeed | bench_airspeed | 50 Hz, zeroed |Δp| < 15 Pa at rest; `air.period_ms 50` gives 20 Hz; optional: blowing gives > 3 m/s |
| range | bench_range | 20 Hz, ≥ 80 % valid, target at ~30 cm reads 150-600 mm; 100 ms budget gives 10 Hz |
| gps | bench_gps | bytes arrive on pin 7, valid NMEA, 5 Hz, < 2 % checksum errors; `gps.rate_hz 1` gives 1 Hz. A fix is reported but not required indoors. `#gpsraw` lines in session.log show the raw text on the wire |
| radio | bench_radio | RC frames and MAVLink traffic arrive, telemetry goes out; optional: sticks sweep their range. Needs the transmitter on |
| sd | bench_sd | 4-bit SDIO: 1 MiB write/read/verify, speeds, raw multi-block read speed; logging at 200 and 2000 lines/s with no errors |
| sd_spi | bench_sd_spi | the same on the old bit-banged SPI driver (`--features sd-spi`), to compare speeds |
| pwm | bench_pwm | all 12 channels hold 1500 µs, sweep works, disarm turns outputs off. No loopback capture yet on this branch: check the pulse with a scope or servo tester |
| system | flight | all sensors healthy at their rates, state machine reaches `disarmed`, throttle stays at its disarmed value |

The limits are deliberately loose, to show the device works. Tighten them in
`tools/bench_plans.py` once you have numbers from your own hardware.

## Manual experiments (live graphs + console)

```sh
python tools/bench.py monitor baro      # graphs for the baro; any device name works
> params baro.
> phase osr_512            # tags the following data (CSV column + shaded in plots.png)
> set baro.osr 512
> restart baro             # watch the graphs change
> quit
```

Everything is recorded in `bench_results/monitor/<date-time>/` the same way, including
`plots.png`. Without a device name, it graphs whatever streams the firmware announces.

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

## Configuration sweeps and quick visual reports

See [SENSOR_CONFIGURATIONS.md](SENSOR_CONFIGURATIONS.md) for supported values, defaults,
actual tested configurations, wiring, and commands to reproduce per-device PNG/HTML reports.
Reports stay in `bench_results/` on the PC that ran them, because git ignores that folder. To keep
one in the repository, add it by hand: `git add -f bench_results/baro/<run>`.
