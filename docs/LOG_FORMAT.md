# Log format

The flight firmware writes the same text lines to USB and to the SD card. Both versions use the same names.

```
#hello,flight,rust,c1f0f75
#schema,baro,t_us,pressure_pa,temp_c
baro,123456789,101325.4,22.15
health,124000000,baro,ok,8123,0,84.0
#param_set,130000000,baro.osr,256
state,140000000,disarmed,arm,manual,ok
```

- **Data lines** start with a stream name and the time since boot. The matching `#schema` line names the columns.
- **Lines that start with `#`** are everything else: replies, settings that changed, problems.
- **Time is in microseconds in Rust (`t_us`) and milliseconds in C++ (`t_ms`).** Read it from the `#schema` line.

## Streams

| Stream | How often | Columns after the time |
|---|---|---|
| `imu` | every sample, 100 Hz | `qw, qx, qy, qz, gx_rps, gy_rps, gz_rps, accuracy` |
| `baro` | every sample, about 84 Hz | `pressure_pa, temp_c` |
| `airspeed` | every sample, 50 Hz | `diff_pa, temp_c, airspeed_mps` |
| `range` | every sample, 20 Hz | `distance_mm, status` |
| `gps` | every position, 5 Hz | `fix, sats, lat_deg, lon_deg, alt_m, speed_mps, course_deg, hdop` |
| `rc` | `log.rc_hz`, 10 Hz | `ch1` to `ch8`, µs |
| `radio` | 1 Hz | `rx_msgs, rx_drops, tx_msgs, tx_drops, rssi, remrssi, gcs_seen` |
| `est` | `log.ctrl_hz`, 20 Hz | `roll_deg, pitch_deg, yaw_deg, p_dps, q_dps, r_dps, alt_m, airspeed_mps, att_ok, alt_ok, air_ok, gps_ok` |
| `ctrl` | `log.ctrl_hz` | `state, armed, roll_cmd, pitch_cmd, yaw_cmd, thr_cmd, loop_us, missed` |
| `pwm` | `log.ctrl_hz` | `ch1` to `ch12`, µs, 0 = no pulses |
| `state` | every state change, and every refused arm or disarm | `from, event, to, result` |
| `sd` | 1 Hz | `ok, bytes, kbps, max_write_us, errors, dropped` |
| `health` | 1 Hz, one line per device | `device, state, ok, errors, rate_hz` |
| `i2c` (Rust only) | 1 Hz, one line per I2C sensor | `device, addr, transactions, errors, max_poll_us, load_pct` |
| `uart` (Rust only) | 1 Hz, `gps` and `radio` | `port, rx_bytes, tx_bytes, rx_overruns, rx_errors, tx_dropped` |

| Column | Meaning |
|---|---|
| `accuracy` | how well the IMU says it's calibrated, 0 to 3 (best) |
| `status` in `range` | 0 is a valid distance, anything else isn't (usually nothing in range) |
| `fix` | 0 none, 1 GPS, 2 differential GPS |
| `alt_m` in `est` | height above where it was last armed or switched on, from the barometer |
| `roll_cmd` to `yaw_cmd`, `thr_cmd` | what the control law asks for: -1 to 1, throttle 0 to 1 |
| `loop_us`, `missed` | how long the control cycle took, and how many cycles started late since boot |
| `kbps` | kilobytes per second, not bits |
| `state`, `ok`, `errors` in `health` | `off`, `starting`, `ok`, `stale` (no recent data) or `fault`, then counts since boot |
| `gcs_seen` | 1 if a ground station was heard in the last 3 s |

## Lines that start with `#`

| Line | When |
|---|---|
| `#hello,<firmware>,<cpp or rust>,<version>` | at boot, and for `hello` |
| `#schema,<stream>,<columns>` | at boot, and for `schema` |
| `#cmd,<t>,<text>` | every console command, as it was typed |
| `#ok,...` `#error,...` `#help,...` | console replies |
| `#param,<name>,<value>,<min>,<max>,<0 now, 1 restart, 2 reboot>,<help>` | for `get` and `params` |
| `#param_set,<t>,<name>,<value>` | after `set`. Changes from a ground station aren't logged. |
| `#status,<t>,<device>,<state>,<ok>,<errors>` | for `status` |
| `#state,<t>,<state>` | for `state` |
| `#i2c_scan,<t>,0x28,...` | for `i2c scan` (Rust only) |
| `#task,<t>,<name>,<priority>,<free stack>` | for `tasks` (C++ only) |
| `#params_loaded,<t>,<count>` | at boot, after reading `PARAMS.TXT` |
| `#params_saved,<t>,<1 or 0>` | after `save`. 0 means it failed, usually because there's no card. |
| `#warn,PARAMS.TXT <why>: <line>` | a line in `PARAMS.TXT` that was ignored |
| `#sd_file,<t>,<name>` | when the log file is opened at boot |
| `#sd_diag,...` | the card that was found, or why it didn't start (Rust only) |
| `#sd_result,<t>,<command>,<1 or 0>,...` | after `sd start`, `stop`, `verify` or `status` (Rust only) |
| `#dropped,<t>,<usb>,<sd>` | lines lost because a buffer was full |
| `#i2c_baro_error,<t>,<status>,<command>` | the first 8 barometer bus errors, on USB only (Rust only) |

## Files on the card

- Each boot starts a new `LOG0000.CSV`, `LOG0001.CSV` and so on. In Rust `sd start` does too, and each file starts
  with its own `#schema` lines, so it can be read without the USB log.
- The file is flushed every second, so a power cut loses about a second.
- If the card fails or is pulled out, the firmware starts it again every 5 s and opens a new file.
- `PARAMS.TXT` on the same card holds the saved [parameters](PARAMETERS.md).

`log off` on the console stops the data lines on USB. In Rust the SD card still gets them. In C++ it stops both.
