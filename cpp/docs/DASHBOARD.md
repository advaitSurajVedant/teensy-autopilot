# Sensor dashboard

This page answers: what the C++ `dashboard` firmware and the PC dashboard tool do, how to start them, and what they show.

Checked against the code on 2026-12-05.

The dashboard is a bench tool. Its firmware reads every sensor and runs a radio link test. It has no control loop and drives no servo outputs. It works with the C++ dashboard firmware only. The newer dashboard, which also shows the Rust flight firmware and the SD card, is in [`rust/tools`](../../rust/README.md#quick-start).

## Start it

| Step | Command, from `cpp/` |
|---|---|
| Open the tool on Windows | double-click `tools/dashboard.bat` |
| Open the tool elsewhere | `python tools/dashboard.py` |
| Use a given serial port | `python tools/dashboard.py --port <port>` |
| Upload the firmware | the "Upload dashboard firmware" button, which runs `pio run -e dashboard -t upload` |
| Upload by hand | `pio run -e dashboard -t upload` |

From: [dashboard.py](../tools/dashboard.py), [dashboard.bat](../tools/dashboard.bat), [platformio.ini](../platformio.ini)

`dashboard.bat` uses `.venv\Scripts\python.exe` if it exists, else `python`. It installs `pyserial` with pip if it cannot import it. The tool needs Python 3 with Tkinter and `pyserial`. Without `--port` it picks the serial port whose USB vendor id is 0x16C0, the Teensy's.

## Firmware

PlatformIO environment `dashboard` builds `src/bench/dashboard_main.cpp` with the core, drivers, platform, services and messages folders.

| Item | Value |
|---|---|
| `#hello` name | `dashboard`, language `cpp` |
| USB console | 115200 baud. Waits up to 2 s for the port at boot. |
| Devices | BNO085, MS5611, MS4525DO, VL53L1X on `Wire` at 400 kHz; GPS on `Serial2` with a 2048-byte RX buffer |
| Log lines | each device's sample line, `health` at 1 Hz, `radio_pair`, `radio_rc` |
| Not present | control loop, servo outputs, SD card, `PARAMS.TXT`, MAVLink radio |
| Console | the standard commands (`hello`, `schema`, `status`, `params`, `get`, `set`, `restart`, `log on`, `log off`) plus `radio_once` |
| Parameters | the device parameters of the five devices, plus `demo.*` |

From: [dashboard_main.cpp](../src/bench/dashboard_main.cpp), [platformio.ini](../platformio.ini)

## Radio link test

The firmware talks to two XR1 radio modules with CRSF frames. XR1 A is flashed as a transmitter and sends RC channels over the air. XR1 B receives them.

| Module | UART | Pins | Baud | Role |
|---|---|---|---|---|
| XR1 A | `Serial4` | RX 16, TX 17 | 400000 | sends CRSF RC frames |
| XR1 B | `Serial1` | RX 0, TX 1 | 420000 | receives them |

From: [dashboard_radio.h](../src/bench/dashboard_radio.h)

| Parameter | Default | Range | What it does |
|---|---|---|---|
| `demo.radio_tx` | 0 | 0..1 | 1 sends CRSF frames to XR1 A |
| `demo.pattern` | 0 | 0..1 | 1 moves channels 1, 2 and 4 by itself, one step every 500 ms; 0 uses the `demo.ch*_us` values |
| `demo.radio_hz` | 100 | 10..250 | requested send rate, Hz |
| `demo.ch1_us` | 1500 | 1000..2000 | channel 1, µs |
| `demo.ch2_us` | 1500 | 1000..2000 | channel 2, µs |
| `demo.ch4_us` | 1500 | 1000..2000 | channel 4, µs |

From: [dashboard_radio.h](../src/bench/dashboard_radio.h)

Channel 3, throttle, and channel 5, AUX1, are always sent at their lowest value. `radio_once` sends one frame.

A received frame counts as a match when channels 1 to 4 are within 5 CRSF units of what was sent and AUX1 is on the same side of center. Frames are checked only while sending and more than 150 ms after the sent values last changed.

| Stream | Fields | Rate |
|---|---|---|
| `radio_pair` | `enabled,tx_packets,rx_packets,matches,checks,a_bytes,b_bytes,bad_crc,tx_drops,lq,rssi_dbm,telemetry_lq,rc_age_ms` | every 500 ms |
| `radio_rc` | `ch1_us,ch2_us,ch3_us,ch4_us,aux1_us` | at most every 50 ms, per received RC frame |

From: [dashboard_radio.h](../src/bench/dashboard_radio.h)

`lq` and `rssi_dbm` come from XR1 B's link statistics frames, `telemetry_lq` from XR1 A's. If no statistics frame arrived in the last 3 s, `lq` and `telemetry_lq` are −1 and `rssi_dbm` is 0.

## PC tool

On connect the tool opens the port at 115200 baud and sends `hello`, `schema`, `params` and `log on`. The screen refreshes every 100 ms.

| Tab | What it does |
|---|---|
| Live sensors | one card each for `imu`, `baro`, `airspeed`, `range`, `gps` and `radio_pair`, and a plot of the last 30 s. A card older than 3 s is marked STALE. Roll, pitch and yaw are computed from the IMU quaternion. |
| Settings | every parameter from `params`. Apply checks the value against min and max, then sends `set`. A device can be restarted. Changes stay in RAM; the dashboard firmware has no `save`. |
| XR1 radio | buttons Start pattern, Start manual, One packet and STOP TX; a value and Send button for channels 1, 2 and 4 |
| Console | raw lines, buttons for `hello`, `status`, `params`, `help`, and a box for any command |

From: [dashboard.py](../tools/dashboard.py), [dashboard_model.py](../tools/dashboard_model.py)

Every line from the board, and every command sent, is saved to `bench_results/dashboard/<YYYYmmdd-HHMMSS>/serial.log`. When the tool disconnects from a board that said `#hello,dashboard`, it sends `set demo.radio_tx 0`, so XR1 A is not left transmitting.

## Limits

| Item | State on 2026-12-05 |
|---|---|
| CI | the `dashboard` environment is not built by CI |
| Tests | no tests cover `dashboard.py` or `dashboard_model.py` |
| Hardware | not recorded as run on hardware in this repository |

From: [ci.yml](../../.github/workflows/ci.yml), [test_firmware_upload.py](../tools/test_firmware_upload.py), [bench_results/README.md](../bench_results/README.md)
