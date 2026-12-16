# Bench testing

How to check one device at a time, with live graphs and a report you can keep, and what has been measured so far.
For a quick pass or fail in seconds, use the [tests](../rust/docs/TESTING.md) instead.

`tools/bench.py` is the same in both versions. Run it from `rust/` or `cpp/`, after the
[setup](../rust/README.md#setup). The commands below use `python` for the one in `.venv`
(`.venv\Scripts\python` on Windows, `.venv/bin/python` elsewhere).

## Running a test

```sh
python tools/bench.py list              # every test and its wiring
python tools/bench.py run baro          # uploads, records, changes settings, checks, writes a report
python tools/bench.py run baro --auto   # leaves out the steps that need you
```

Each test uploads a firmware that runs only that device's driver, so if it fails, the problem is that device or its
wiring. You can leave the other sensors plugged in.

A window shows live graphs, and a banner says what to do. Then it prints PASS or FAIL and where the report is:
`bench_results/<device>/<date-time>/report.md`, with plots, the raw log and one CSV per stream next to it. Git
ignores that folder. To keep a report in the repository, add it with `git add -f`.

| Test | What it checks |
|---|---|
| `baro` | 70 to 110 kPa, low noise, faster and noisier at a lower `baro.osr` |
| `imu` | 100 Hz, a valid quaternion, no rotation at rest, 50 Hz when asked |
| `airspeed` | 50 Hz, near zero in still air, more than 3 m/s when you blow into it |
| `range` | 20 Hz, a target at about 30 cm, 10 Hz when asked |
| `gps` | 5 Hz, valid sentences, 1 Hz when asked. It doesn't need a fix. |
| `radio` | sticks and messages arrive. The transmitter has to be on and in MAVLink mode. |
| `sd` | writes 1 MiB and reads it back, then logs 200 and 2000 lines a second |
| `sd_spi` (Rust) | the same with the older card driver |
| `pwm` | the [servo outputs](#servo-outputs) |
| `system` | the flight firmware with everything connected: rates, health, and that it stays disarmed |

The limits are loose. They're in `tools/bench_plans.py`, so tighten them once you know your hardware.

### More tools

```sh
python tools/bench.py monitor baro      # live graphs and a console, records everything
python tools/config_sweep.py imu        # tries every useful setting of imu, baro, gps or range
python tools/flight_soak.py             # Rust: a minute of flight firmware, fails on any new sensor error
python tools/radio_link_check.py --port COM5   # Rust: asks the Teensy for parameters over the radio
```

`radio_link_check.py` needs `pip install pymavlink` and a MAVLink ground radio on that port, not the Teensy's USB.

## Servo outputs

**These haven't been tested.** No servo, ESC or scope has ever been connected. The Teensy timed its own 1000 µs pulse
on pin 2, and that's all. When you start:

1. **Take the props off**, and leave them off until every step here works.
2. Put a scope or a servo tester on pin 2 and run `python tools/bench.py run pwm`. It holds all 12 outputs at 1500 µs,
   then sweeps them from 1000 to 2000 µs. Do the same for the other 11 pins.
3. Connect one servo. Power it from its own 5 V supply, not from the Teensy, and join the grounds.
4. Load the flight firmware, arm it with the Pocket, and check which way each surface moves. `outN.rev 1` reverses
   one.
5. Connect the ESC last. Check that the motor stays off while disarmed, and that failsafe stops it.

## What has been measured

On the breadboard, between 2026-11-30 and 2026-12-06:

| Device | Result |
|---|---|
| IMU | passed. 50, 100 and 200 Hz come out as 49.9, 99.9 and 199.7 |
| Barometer | passed. 69 Hz at `baro.osr` 4096 up to 208 Hz at 256, about 84 Hz in the flight firmware |
| GPS | passed at 1, 2, 5 and 10 Hz and all five baud rates, with no checksum errors. It gets a fix outdoors, not indoors. |
| Rangefinder | rates passed from 5 to 50 Hz in Rust. The C++ driver gave 5.4 Hz instead of 10 with a 100 ms budget. |
| Airspeed | passed at 50 and 20 Hz in still air, with the C++ driver. The Rust driver runs at 50 Hz in the flight firmware. |
| Receiver | about 190 messages a second, channels 1 to 8 |
| SD card | 16 kB/s of log, slowest write about 60 ms |
| Everything together, Rust flight firmware | every device ok, 100 Hz control loop, disarmed |

**Not checked yet:** rangefinder distances, airspeed with real airflow, the barometer's absolute pressure, which way
the IMU axes point, and the servo outputs.

## Without a board

A simulated barometer bench runs on Linux and macOS, so you can try the tool. From `rust/`:

```sh
python tools/sim_pty.py cargo run -q -p autopilot --example sim_bench_baro --features testkit
# in another terminal, with the port it printed:
python tools/bench.py run baro --no-upload --auto --port /dev/pts/5
```
