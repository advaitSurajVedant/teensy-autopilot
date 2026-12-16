# Parameters

Every setting of the flight firmware. Both versions have the same 123, with the same names and defaults.

## Changing one

| How | What to do |
|---|---|
| USB console (the dashboard's Console tab, or any serial monitor) | `set baro.osr 1024`, then `save` |
| Ground station over the radio | the usual parameter screen (MAVLink `PARAM_SET`), then `save` on the console |
| SD card | edit `PARAMS.TXT`, one `name=value` per line |

- `save` writes every parameter to `PARAMS.TXT`, and the firmware reads that file at boot. Without a card, changes
  are gone after a reboot.
- `get <name>` shows one parameter, `params baro.` shows every one that starts with `baro.`.
- A value outside the range is refused.

The last column of the tables below is when a change takes effect:

| Applies | When |
|---|---|
| now | on the next cycle |
| restart | after `restart <device>` on the console (`imu`, `baro`, `airspeed`, `range`, `gps`, `radio` or `all`) |
| reboot | after `save` and a reboot |

## System

| Name | Default | Range | What it does | Applies |
|---|---|---|---|---|
| `sys.loop_hz` | 100 | 20 to 400 | control loop rate, Hz | reboot |
| `sys.req_air` | 1 | 0, 1 | 1 = the airspeed sensor has to work before it arms | now |
| `sys.req_gps` | 0 | 0, 1 | 1 = it needs a GPS fix before it arms | now |
| `sys.console_arm` | 0 | 0, 1 | 1 = allow `arm` and `disarm` on the USB console. Doesn't affect the ground station. | now |
| `i2c.hz` | 400000 | 100000 to 1000000 | sensor bus speed. Rust only has two: 400000 and up is 400 kHz, anything lower is 100 kHz. | reboot |
| `pwm.rate_hz` | 50 | 40 to 400 | servo frame rate, Hz | reboot |
| `log.ctrl_hz` | 20 | 0 to 100 | rate of the `est`, `ctrl` and `pwm` log lines, 0 = off | now (C++: reboot) |
| `log.rc_hz` | 10 | 0 to 100 | rate of the `rc` log lines, 0 = off | now |
| `log.sd` | 1 | 0, 1 | also log to the SD card | now |

## Sticks and switches

| Name | Default | Range | What it does | Applies |
|---|---|---|---|---|
| `rc.roll_ch`, `rc.pitch_ch`, `rc.thr_ch`, `rc.yaw_ch` | 1, 2, 3, 4 | 1 to 8 | channel of each stick | now |
| `rc.arm_ch`, `rc.mode_ch` | 5, 6 | 1 to 8 | channel of the arm and mode switches | now |
| `rc.timeout_ms` | 500 | 100 to 5000 | the radio counts as lost after this long without sticks | now |
| `rc.thr_low_us` | 1100 | 900 to 1300 | the throttle counts as low at or below this | now |

## Estimator and stabilize

The gains are placeholders. Nobody has tuned them. [CONTROL.md](CONTROL.md#control-laws) has the formulas.

| Name | Default | Range | What it does | Applies |
|---|---|---|---|---|
| `est.mount_roll`, `est.mount_pitch`, `est.mount_yaw` | 0 | ±180, ±90, ±180 | how the IMU is turned in the airframe, degrees | now |
| `est.gps_min_sats` | 6 | 4 to 20 | satellites needed for a valid position | now |
| `stab.max_roll` | 45 | 5 to 80 | bank angle at full stick, degrees | now |
| `stab.max_pitch` | 25 | 5 to 60 | pitch angle at full stick, degrees | now |
| `stab.roll_kp`, `stab.pitch_kp` | 0.8 | 0 to 10 | P gain, output per radian | now |
| `stab.roll_ki`, `stab.pitch_ki` | 0.1 | 0 to 10 | I gain, output per radian second | now |
| `stab.roll_kd`, `stab.pitch_kd` | 0.05 | 0 to 2 | D gain on the gyro, output per radian per second | now |

## Servo outputs

`N` is 1 to 12. These all apply now. [CONTROL.md](CONTROL.md#servo-outputs) has the function codes.

| Name | Default | Range | What it does |
|---|---|---|---|
| `outN.func` | 1, 2, 3, 4 on outputs 1 to 4, 0 on the rest | 0 to 18 | what the output drives |
| `outN.min` | 1000 | 800 to 2200 | pulse at -1, or at no throttle, µs |
| `outN.trim` | 1500 | 800 to 2200 | pulse at 0, µs |
| `outN.max` | 2000 | 800 to 2200 | pulse at +1, or at full throttle, µs |
| `outN.rev` | 0 | 0, 1 | 1 = reversed |
| `outN.disarm` | 1500 on 1, 2 and 4, 1000 on 3, 0 on the rest | 0 to 2200 | pulse while disarmed, µs. 0 = no pulses. |

## Sensors

| Name | Default | Range | What it does | Applies |
|---|---|---|---|---|
| `imu.rate_hz` | 100 | 1 to 400 | report rate, Hz. Keep it at 20 or more: the IMU counts as lost after 100 ms without data. | restart |
| `imu.game_rot` | 0 | 0, 1 | 1 = attitude without the magnetometer | restart |
| `imu.timeout_ms` | 1000 | 100 to 10000 | restart the IMU after this long without data | now |
| `baro.osr` | 4096 | 256 to 4096 | oversampling: 256, 512, 1024, 2048 or 4096. Lower is faster and noisier. | restart |
| `baro.temp_every` | 5 | 1 to 100 | pressure readings per temperature reading | now |
| `air.range_psi` | 1 | 0.1 to 15 | full scale of the sensor, ± psi | now |
| `air.type` | 0 | 0, 1 | the sensor's output type: 0 = A, 1 = B | now |
| `air.period_ms` | 20 | 5 to 1000 | time between readings. Keep it at 100 or less: the sensor counts as lost after 200 ms. | now |
| `air.zero_pa` | 0 | -500 to 500 | pressure offset, Pa. 0 = measure it at startup. | now |
| `air.reverse` | 0 | 0, 1 | 1 = the two tubes are swapped | now |
| `air.density` | 1.225 | 0.5 to 1.5 | air density, kg/m³ | now |
| `range.mode` | 2 | 0 to 2 | 0 short, 1 medium, 2 long. In Rust 1 is also long. | restart |
| `range.budget_ms` | 50 | 20 to 500 | time per measurement: 20, 33, 50, 100, 200 or 500. Rust doesn't start the sensor with any other value. | restart |
| `range.period_ms` | 50 | 20 to 1000 | time between measurements. The sensor uses the longer of the two. Keep it below 500. | restart |
| `gps.rate_hz` | 5 | 1 to 10 | positions per second. Use 57600 baud for 10. | restart |
| `gps.baud` | 9600 | 9600 to 115200 | 9600, 19200, 38400, 57600 or 115200 | restart |

## Radio

| Name | Default | Range | What it does | Applies |
|---|---|---|---|---|
| `radio.baud` | 460800 | 9600 to 2000000 | has to match the receiver | restart |
| `radio.sysid` | 1 | 1 to 254 | our MAVLink system id. Rust ignores sticks sent to another id. | reboot |
| `tel.att_hz` | 10 | 0 to 50 | `ATTITUDE` messages per second | now |
| `tel.pos_hz` | 5 | 0 to 20 | `GLOBAL_POSITION_INT` | now |
| `tel.hud_hz` | 5 | 0 to 20 | `VFR_HUD` | now |
| `tel.gps_hz` | 2 | 0 to 10 | `GPS_RAW_INT` | now |

## Not parameters

These are fixed in the code: the switch thresholds (1300, 1500 and 1700 µs), the PID limits (0.2 and 1), the I2C
addresses and the pins ([WIRING.md](WIRING.md)).
