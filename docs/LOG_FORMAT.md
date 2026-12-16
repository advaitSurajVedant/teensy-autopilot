# Log format

This page answers: which lines the flight firmware writes to USB and to the SD card, what each field means, and how the C++ and Rust logs differ.

Checked against the code on 2026-12-15.

## Line shape

Every line is plain text, comma-separated, ending in a newline. A line is at most 256 characters.

| Kind | Shape | Example |
|---|---|---|
| Data line | `<stream>,<t>,<field>,...` | `baro,123456,101325.4,22.15` |
| Schema line | `#schema,<stream>,<time column>,<field>,...` | `#schema,baro,t_ms,pressure_pa,temp_c` |
| Meta line | `#<kind>,...` | `#param_set,130000,baro.osr,256` |

From: [log_line.h](../cpp/src/core/log_line.h), [log_line/mod.rs](../rust/autopilot/src/core/log_line/mod.rs), [health_report.h](../cpp/src/services/health_report.h), [health_report/mod.rs](../rust/autopilot/src/services/health_report/mod.rs)

The time unit differs between the versions:

| Version | Time column | Unit | Source of `t` |
|---|---|---|---|
| C++ | `t_ms` | ms since boot | `millis()` |
| Rust | `t_us` | µs since boot | the firmware clock |

From: [health_report.h](../cpp/src/services/health_report.h), [console.cpp](../cpp/src/services/console.cpp), [health_report/mod.rs](../rust/autopilot/src/services/health_report/mod.rs)

A reader should take the unit from the `#schema` line, not assume it.

## Data streams

The stream names and field names are the same in both versions, except `i2c` and `uart`, which only Rust writes.

| Stream | Fields after `t` | Rate | Written by |
|---|---|---|---|
| `imu` | `qw,qx,qy,qz,gx_rps,gy_rps,gz_rps,accuracy` | one per sample, `imu.rate_hz` | sensors task |
| `baro` | `pressure_pa,temp_c` | one per sample | sensors task |
| `airspeed` | `diff_pa,temp_c,airspeed_mps` | one per sample, every `air.period_ms` | sensors task |
| `range` | `distance_mm,status` | one per sample. Readings with status ≠ 0 are logged too. | sensors task |
| `gps` | `fix,sats,lat_deg,lon_deg,alt_m,speed_mps,course_deg,hdop` | one per NMEA RMC epoch, `gps.rate_hz` | gps task |
| `rc` | `ch1,...,ch8` in µs | at most `log.rc_hz`, default 10 Hz | radio task |
| `radio` | `rx_msgs,rx_drops,tx_msgs,tx_drops,rssi,remrssi,gcs_seen` | 1 Hz | radio task |
| `est` | `roll_deg,pitch_deg,yaw_deg,p_dps,q_dps,r_dps,alt_m,airspeed_mps,att_ok,alt_ok,air_ok,gps_ok` | `log.ctrl_hz`, default 20 Hz | control task |
| `ctrl` | `state,armed,roll_cmd,pitch_cmd,yaw_cmd,thr_cmd,loop_us,missed` | `log.ctrl_hz` | control task |
| `pwm` | `ch1,...,ch12` in µs, 0 = no pulses | `log.ctrl_hz` | control task |
| `state` | `from,event,to,result` | on every state change, and on every refused arm or disarm. `result` is `ok` or `refused`. | control task |
| `sd` | `ok,bytes,kbps,max_write_us,errors,dropped` | 1 Hz | sd task |
| `health` | `device,state,ok,errors,rate_hz` | 1 Hz, one line per device | usb or console task |
| `i2c` | `device,addr,transactions,errors,max_poll_us,load_pct` | Rust only. 1 Hz, one line per I2C device. | sensors task |
| `uart` | `port,rx_bytes,tx_bytes,rx_overruns,rx_errors,tx_dropped` | Rust only. 1 Hz per port, gps and radio. | gps and radio tasks |

From: [samples.h](../cpp/src/messages/samples.h), [vehicle.h](../cpp/src/messages/vehicle.h), [flight_core.h](../cpp/src/app/flight_core.h), [sd_logger.h](../cpp/src/services/sd_logger.h), [flight_main.cpp](../cpp/src/app/flight_main.cpp), [messages/mod.rs](../rust/autopilot/src/messages/mod.rs), [vehicle.rs](../rust/autopilot/src/messages/vehicle.rs), [machine.rs](../rust/autopilot/src/modes/machine.rs), [sd.rs](../rust/firmware/src/platform/sd.rs), [i2c/mod.rs](../rust/autopilot/src/drivers/i2c/mod.rs), [device/mod.rs](../rust/autopilot/src/drivers/device/mod.rs), [logging.rs](../rust/firmware/src/flight/logging.rs)

Field notes:

| Field | Meaning |
|---|---|
| `accuracy` | BNO085 status bits & 3, 0 to 3 |
| `gx_rps` and similar | rad/s |
| `p_dps`, `q_dps`, `r_dps` | body rates in deg/s |
| `alt_m` in `est` | barometric altitude relative to the reference, m |
| `att_ok`, `alt_ok`, `air_ok`, `gps_ok` | 1 or 0, the estimator's valid flags |
| `state` in `ctrl` | flight state name, for example `disarmed` |
| `roll_cmd` ... `thr_cmd` | control law output; roll, pitch, yaw in -1..1, throttle in 0..1 |
| `loop_us` | time the control step took, µs |
| `missed` | count of late control cycles since boot |
| `kbps` in `sd` | bytes per ms, which is kB/s |
| `state` in `health` | `off`, `starting`, `ok`, `stale` or `fault` |
| `ok`, `errors` in `health` | counts of good samples and errors |
| `gcs_seen` in `radio` | 1 if a ground station heartbeat arrived in the last 3 s |

From: [samples.h](../cpp/src/messages/samples.h), [vehicle.h](../cpp/src/messages/vehicle.h), [health.h](../cpp/src/core/health.h), [messages/mod.rs](../rust/autopilot/src/messages/mod.rs), [health/mod.rs](../rust/autopilot/src/core/health/mod.rs)

## Schema order

The `schema` command and boot print one `#schema` line per stream, in this order.

| Version | Order |
|---|---|
| C++ | imu, baro, airspeed, range, gps, rc, health, radio, est, ctrl, state, pwm, sd |
| Rust | imu, baro, airspeed, range, gps, rc, radio, est, ctrl, state, pwm, i2c, uart, sd, health |

From: [console.cpp](../cpp/src/services/console.cpp), [flight_main.cpp](../cpp/src/app/flight_main.cpp), [console/mod.rs](../rust/autopilot/src/services/console/mod.rs), [logging.rs](../rust/firmware/src/flight/logging.rs)

## Meta lines

| Line | When | C++ | Rust |
|---|---|---|---|
| `#hello,<name>,<lang>,<version>` | boot and the `hello` command. `name` is `flight`, `lang` is `cpp` or `rust`. | yes | yes |
| `#schema,...` | boot and the `schema` command | yes | yes |
| `#param,<name>,<value>,<min>,<max>,<flags>,<help>` | `params [prefix]` and `get <name>`. Flags: 0 live, 1 restart, 2 reboot. | yes | yes |
| `#param_set,<t>,<name>,<value>` | console `set` only. MAVLink `PARAM_SET` and `PARAMS.TXT` do not write it. | yes | yes |
| `#cmd,<t>,<line>` | echo of every console command | yes | yes |
| `#status,<t>,<device>,<state>,<ok>,<errors>` | `status` command | yes | yes |
| `#state,<t>,<name>` | `state` command | yes | yes |
| `#task,<t>,<name>,<priority>,<free stack bytes>` | `tasks` command | yes | no |
| `#i2c_scan,<t>,0xNN,...` or `none` | `i2c scan` command | no | yes |
| `#dropped,<t>,<usb>,<sd>` | lines dropped because a buffer was full | every 1 s while either count is above 0 | when a count changes, checked every 1 s |
| `#sd_file,<t>,<name>` | the SD log file was opened at boot | yes | yes |
| `#sd_diag,<card, bus and clock, or why it failed>` | boot and the `sd status` command | no | yes |
| `#sd_result,<t>,<command>,<0 or 1>,...` | reply to `sd start`, `stop`, `verify` or `status` | no | yes |
| `#params_loaded,<t>,<applied>` | after reading `PARAMS.TXT` at boot | adds a `rejected` count | applied count only |
| `#params_saved,<t>,<0 or 1>` | after `save` | yes | yes |
| `#warn,PARAMS.TXT <reason>: <line>` | a bad line in `PARAMS.TXT` | yes | yes |
| `#ok,<text>`, `#error,<text>`, `#help,<text>` | console replies | yes | yes |

From: [console.cpp](../cpp/src/services/console.cpp), [flight_main.cpp](../cpp/src/app/flight_main.cpp), [sd_logger.cpp](../cpp/src/services/sd_logger.cpp), [console/mod.rs](../rust/autopilot/src/services/console/mod.rs), [commands.rs](../rust/firmware/src/flight/commands.rs), [logging.rs](../rust/firmware/src/flight/logging.rs), [sd.rs task](../rust/firmware/src/flight/tasks/sd.rs), [platform sd.rs](../rust/firmware/src/platform/sd.rs), [i2c/mod.rs](../rust/autopilot/src/drivers/i2c/mod.rs)

## USB and SD: same lines or not

Every line goes into two buffers, one for USB and one for SD. With default settings both get the same lines. Three things change that.

| Control | C++ | Rust |
|---|---|---|
| `log off` console command | stops sensor samples, `rc`, `radio`, `est`, `ctrl`, `pwm` and `sd` lines at the source, so USB and SD both lose them. `state`, `health` and `#` lines still go out. | stops data lines on USB only. SD keeps all lines. `state`, `health`, `i2c` and `#` lines still go to USB. |
| `log.sd 0` | nothing more is written to the SD buffer | same |
| USB port not open | lines are taken from the USB buffer and discarded while DTR is not set | same |

From: [flight_main.cpp](../cpp/src/app/flight_main.cpp), [logging.rs](../rust/firmware/src/flight/logging.rs), [console.rs](../rust/firmware/src/flight/tasks/console.rs)

| Buffer | Size | When full |
|---|---|---|
| USB | 16384 bytes | the whole line is dropped and counted |
| SD | 32768 bytes | the whole line is dropped and counted |

From: [flight_main.cpp](../cpp/src/app/flight_main.cpp), [logging.rs](../rust/firmware/src/flight/logging.rs)

## Boot sequence

| Step | C++ | Rust |
|---|---|---|
| 1 | `setup()` writes `#hello` | init reads `PARAMS.TXT` and keeps the warnings |
| 2 | reads `PARAMS.TXT`; bad lines give `#warn` | the sd task writes the warnings, `#params_loaded`, `#sd_diag`, then `#sd_file` if the card opened |
| 3 | `#params_loaded` | the console task waits 1 s, then writes `#hello` and the `#schema` lines |
| 4 | `#schema` lines, then the tasks start | |
| 5 | the sd task writes `#sd_file` if the card opened | |

From: [flight_main.cpp](../cpp/src/app/flight_main.cpp), [flight.rs](../rust/firmware/src/bin/flight.rs), [sd.rs task](../rust/firmware/src/flight/tasks/sd.rs), [console.rs](../rust/firmware/src/flight/tasks/console.rs)

## SD files

Each boot opens a new file, `LOG0000.CSV` and upward. In Rust, `sd start` after `sd stop` opens a new one too. With default settings the file holds the same lines as USB. Rust also starts every file with `#hello,sdlog,rust` and the `#schema` lines, so a file can be read on its own. If the card fails, the sd task tries again every 5 s. C++ flushes the file every 1000 ms. Rust flushes every 1 s.

From: [sd_logger.cpp](../cpp/src/services/sd_logger.cpp), [platform sd.rs](../rust/firmware/src/platform/sd.rs), [sd.rs task](../rust/firmware/src/flight/tasks/sd.rs)
