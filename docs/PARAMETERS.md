# Parameters

This page answers: which settings the flight firmware has, what each one does, its default and range, and when a change takes effect.

Checked against the code on 2026-12-05.

## Count

Both versions register the same 123 flight parameters: 51 named one by one, plus 6 per output channel for 12 channels (72). The 51 names are identical in both versions.

| Version | Named | Per channel | Total | Command, run in the version's folder |
|---|---|---|---|---|
| C++ | 51 | 72, from a `snprintf` loop in `Mixer::register_params` | 123 | `grep -rhoE 'add_(int\|float)\("[a-z0-9_.]+"' src --include=*.cpp --exclude-dir=bench \| wc -l` |
| Rust | 51 | 12 from `function_params!`, 60 from `calibration_params!` | 123 | `grep -rhE '^\s+[a-z_0-9.]+: (Int\|Float) "' autopilot/src firmware/src/flight --include=*.rs --exclude=tests.rs \| wc -l` |

From: [mixer.cpp](../cpp/src/algorithms/mixer.cpp), [mixer/mod.rs](../rust/autopilot/src/control/mixer/mod.rs), [outputs/mod.rs](../rust/autopilot/src/outputs/mod.rs)

The bench and dashboard firmwares register extra parameters. They are not listed here.

## When a change applies

| Flag | Meaning |
|---|---|
| live | used from the next cycle or poll |
| restart | applied when the device restarts: console `restart <device>`, or the driver re-initialising after errors |
| reboot | read once at boot. Save it, then reboot. |

From: [params.h](../cpp/src/core/params.h), [params/mod.rs](../rust/autopilot/src/core/params/mod.rs)

The only flag that differs between the versions is `log.ctrl_hz`: reboot in C++, live in Rust.

## System

| Name | Default | Unit | Range | What it does | Version |
|---|---|---|---|---|---|
| `sys.loop_hz` | 100 | Hz | 20..400 | Control loop rate. Reboot. C++ period is `1000 / hz` ms, integer division. Rust period is `1e6 / hz` µs. | both |
| `sys.req_air` | 1 | 0/1 | 0..1 | Airspeed sensor must be ok to be "sensors ready" and to arm. Live. | both |
| `sys.req_gps` | 0 | 0/1 | 0..1 | GPS fix must be valid to be "sensors ready" and to arm. Live. | both |
| `sys.console_arm` | 0 | 0/1 | 0..1 | Allow `arm` and `disarm` from the USB console. Live. | both |

From: [flight_core.cpp](../cpp/src/app/flight_core.cpp), [flight_core.h](../cpp/src/app/flight_core.h), [config.rs](../rust/autopilot/src/app/config.rs), [events.rs](../rust/autopilot/src/modes/events.rs)

## RC input

RC means radio control: the pilot's 8 channels in µs. All are live.

| Name | Default | Unit | Range | What it does | Version |
|---|---|---|---|---|---|
| `rc.thr_ch` | 3 | channel | 1..8 | Throttle channel, for flying and for the arming check | both |
| `rc.arm_ch` | 5 | channel | 1..8 | Arm switch channel | both |
| `rc.mode_ch` | 6 | channel | 1..8 | Mode switch channel. ≥ 1500 µs selects stabilize. | both |
| `rc.timeout_ms` | 500 | ms | 100..5000 | RC counts as lost when the last sample is older than this | both |
| `rc.thr_low_us` | 1100 | µs | 900..1300 | Throttle counts as low at or below this | both |
| `rc.roll_ch` | 1 | channel | 1..8 | Roll stick channel | both |
| `rc.pitch_ch` | 2 | channel | 1..8 | Pitch stick channel | both |
| `rc.yaw_ch` | 4 | channel | 1..8 | Yaw stick channel | both |

From: [flight_core.cpp](../cpp/src/app/flight_core.cpp), [event_detector.h](../cpp/src/state_machine/event_detector.h), [config.rs](../rust/autopilot/src/app/config.rs), [events.rs](../rust/autopilot/src/modes/events.rs), [sticks/mod.rs](../rust/autopilot/src/control/sticks/mod.rs)

## Estimator

AHRS means attitude and heading reference system; here the BNO085 IMU. All are live.

| Name | Default | Unit | Range | What it does | Version |
|---|---|---|---|---|---|
| `est.mount_roll` | 0 | deg | -180..180 | Roll of the IMU board relative to the airframe | both |
| `est.mount_pitch` | 0 | deg | -90..90 | Pitch of the IMU board relative to the airframe | both |
| `est.mount_yaw` | 0 | deg | -180..180 | Yaw of the IMU board relative to the airframe | both |
| `est.gps_min_sats` | 6 | satellites | 4..20 | Fewer satellites than this means GPS not valid | both |

From: [estimator.cpp](../cpp/src/algorithms/estimator.cpp), [ahrs/mod.rs](../rust/autopilot/src/estimation/ahrs/mod.rs)

## Stabilize law

All are live. The gain defaults are placeholders and have not been flight-tested.

| Name | Default | Unit | Range | What it does | Version |
|---|---|---|---|---|---|
| `stab.max_roll` | 45 | deg | 5..80 | Bank angle at full roll stick | both |
| `stab.max_pitch` | 25 | deg | 5..60 | Pitch angle at full pitch stick | both |
| `stab.roll_kp` | 0.8 | per rad | 0..10 | Roll P gain | both |
| `stab.roll_ki` | 0.1 | per rad·s | 0..10 | Roll I gain | both |
| `stab.roll_kd` | 0.05 | per rad/s | 0..2 | Roll D gain, on the gyro rate p | both |
| `stab.pitch_kp` | 0.8 | per rad | 0..10 | Pitch P gain | both |
| `stab.pitch_ki` | 0.1 | per rad·s | 0..10 | Pitch I gain | both |
| `stab.pitch_kd` | 0.05 | per rad/s | 0..2 | Pitch D gain, on the gyro rate q | both |

From: [controller.cpp](../cpp/src/algorithms/controller.cpp), [controller.h](../cpp/src/algorithms/controller.h), [stabilize.rs](../rust/autopilot/src/control/laws/stabilize.rs)

The integrator limit 0.2 and output limit 1.0 are fixed in code. See [CONTROL.md](CONTROL.md).

## Outputs and mixer

N is 1 to 12. All are live. The mixer turns roll, pitch, yaw and throttle demands into one value per channel.

| Name | Default | Unit | Range | What it does | Version |
|---|---|---|---|---|---|
| `outN.func` | 1, 2, 3, 4 on channels 1 to 4; 0 on 5 to 12 | code | 0..18 | Channel function: 0 none, 1 aileron, 2 elevator, 3 throttle, 4 rudder, 5/6 elevon left/right, 7/8 V-tail left/right, 11 to 18 RC passthrough of channel 1 to 8 | both |
| `outN.min` | 1000 | µs | 800..2200 | Pulse at -1, or at throttle 0 | both |
| `outN.trim` | 1500 | µs | 800..2200 | Pulse at 0 | both |
| `outN.max` | 2000 | µs | 800..2200 | Pulse at +1, or at full throttle | both |
| `outN.rev` | 0 | 0/1 | 0..1 | Reverse a surface. Rust also reverses throttle; C++ ignores it for throttle. | both |
| `outN.disarm` | 1500 on 1, 2, 4; 1000 on 3; 0 on 5 to 12 | µs | 0..2200 | Pulse while not armed. 0 means no pulses. | both |

From: [mixer.cpp](../cpp/src/algorithms/mixer.cpp), [mixer.h](../cpp/src/algorithms/mixer.h), [mixer/mod.rs](../rust/autopilot/src/control/mixer/mod.rs), [outputs/mod.rs](../rust/autopilot/src/outputs/mod.rs)

The help text differs. C++ gives every `outN.*` the help "actuator channel". Rust gives each suffix its own help.

## Board and logging

| Name | Default | Unit | Range | What it does | Version |
|---|---|---|---|---|---|
| `i2c.hz` | 400000 | Hz | 100000..1000000 | I2C clock. Reboot. C++ passes the value to the bus. Rust only has 100 kHz and 400 kHz: ≥ 400000 gives 400 kHz, anything lower gives 100 kHz. | both |
| `pwm.rate_hz` | 50 | Hz | 40..400 | Servo frame rate. Reboot. | both |
| `log.rc_hz` | 10 | Hz | 0..100 | Rate of `rc` log lines. 0 turns them off. Live. | both |
| `log.ctrl_hz` | 20 | Hz | 0..100 | Rate of `est`, `ctrl` and `pwm` log lines. 0 turns them off. C++: reboot, read once when the control task starts. Rust: live. | both |
| `log.sd` | 1 | 0/1 | 0..1 | Also write log lines to the SD card. Live. | both |

From: [flight_main.cpp](../cpp/src/app/flight_main.cpp), [settings.rs](../rust/firmware/src/flight/settings.rs), [board.rs](../rust/firmware/src/board.rs)

## IMU, BNO085

| Name | Default | Unit | Range | What it does | Version |
|---|---|---|---|---|---|
| `imu.rate_hz` | 100 | Hz | 1..400 | Report rate for the rotation and gyro reports. Restart. | both |
| `imu.game_rot` | 0 | 0/1 | 0..1 | 1 uses the game rotation vector, which has no magnetometer. Restart. | both |
| `imu.timeout_ms` | 1000 | ms | 100..10000 | Re-initialise the IMU when no report arrives for this long. Live. | both |

From: [bno085.cpp](../cpp/src/drivers/bno085/bno085.cpp), [bno085/mod.rs](../rust/autopilot/src/drivers/bno085/mod.rs)

## Barometer, MS5611

| Name | Default | Unit | Range | What it does | Version |
|---|---|---|---|---|---|
| `baro.osr` | 4096 | samples | 256..4096 | Oversampling ratio. Restart. Only 256, 512, 1024, 2048 and 4096 are valid. For another value, C++ resets the parameter to 4096; Rust uses the 4096 timing but keeps the value. | both |
| `baro.temp_every` | 5 | samples | 1..100 | Pressure samples per temperature sample. Live. | both |

From: [ms5611.cpp](../cpp/src/drivers/ms5611/ms5611.cpp), [ms5611/mod.rs](../rust/autopilot/src/drivers/ms5611/mod.rs)

## Airspeed, MS4525DO

All are live.

| Name | Default | Unit | Range | What it does | Version |
|---|---|---|---|---|---|
| `air.range_psi` | 1.0 | psi | 0.1..15 | Sensor full scale, ± this value | both |
| `air.type` | 0 | code | 0..1 | 0 = output type A, 10 to 90 %. 1 = type B, 5 to 95 %. | both |
| `air.period_ms` | 20 | ms | 5..1000 | Read interval | both |
| `air.zero_pa` | 0 | Pa | -500..500 | Zero offset. 0 means measure it at startup from 50 readings. | both |
| `air.reverse` | 0 | 0/1 | 0..1 | 1 if the pitot and static tubes are swapped | both |
| `air.density` | 1.225 | kg/m³ | 0.5..1.5 | Air density for the airspeed formula | both |

From: [ms4525do.cpp](../cpp/src/drivers/ms4525do/ms4525do.cpp), [ms4525do.h](../cpp/src/drivers/ms4525do/ms4525do.h), [ms4525do/mod.rs](../rust/autopilot/src/drivers/ms4525do/mod.rs)

After the startup zero, C++ writes the measured offset into `air.zero_pa`. A later restart then skips zeroing, and `save` stores the offset. Rust keeps the offset inside the driver and leaves the parameter at 0.

## Rangefinder, VL53L1X

All need a restart.

| Name | Default | Unit | Range | What it does | Version |
|---|---|---|---|---|---|
| `range.mode` | 2 | code | 0..2 | Distance mode. Help text: "0 short, 1 medium, 2 long". C++ uses all three. Rust uses short for 0 and long for 1 and 2. | both |
| `range.budget_ms` | 50 | ms | 20..500 | Timing budget per measurement | both |
| `range.period_ms` | 50 | ms | 20..1000 | Measurement period. The sensor runs at `max(period, budget)`. | both |

From: [vl53l1x.cpp](../cpp/src/drivers/vl53l1x/vl53l1x.cpp), [vl53l1x/mod.rs](../rust/autopilot/src/drivers/vl53l1x/mod.rs)

## GPS

Both need a restart.

| Name | Default | Unit | Range | What it does | Version |
|---|---|---|---|---|---|
| `gps.baud` | 9600 | baud | 9600..115200 | UART baud to switch the module to | both |
| `gps.rate_hz` | 5 | Hz | 1..10 | Fixes per second, sent to the module | both |

From: [gps_nmea.cpp](../cpp/src/drivers/gps/gps_nmea.cpp), [gps/mod.rs](../rust/autopilot/src/drivers/gps/mod.rs)

## Radio and telemetry

| Name | Default | Unit | Range | What it does | Version |
|---|---|---|---|---|---|
| `radio.baud` | 460800 | baud | 9600..2000000 | Radio UART baud. Restart. | both |
| `radio.sysid` | 1 | id | 1..254 | Our MAVLink system id. Reboot. | both |
| `tel.att_hz` | 10 | Hz | 0..50 | `ATTITUDE` message rate. Live. | both |
| `tel.pos_hz` | 5 | Hz | 0..20 | `GLOBAL_POSITION_INT` message rate. Live. | both |
| `tel.hud_hz` | 5 | Hz | 0..20 | `VFR_HUD` message rate. Live. | both |
| `tel.gps_hz` | 2 | Hz | 0..10 | `GPS_RAW_INT` message rate. Live. | both |

From: [mavlink_radio.cpp](../cpp/src/drivers/radio/mavlink_radio.cpp), [telemetry.cpp](../cpp/src/services/telemetry.cpp), [radio/mod.rs](../rust/autopilot/src/drivers/radio/mod.rs), [telemetry/mod.rs](../rust/autopilot/src/services/telemetry/mod.rs)

## Fixed in code, not parameters

| Setting | Value | Where |
|---|---|---|
| Arm switch thresholds | low ≤ 1300 µs, high ≥ 1700 µs | event detector |
| Mode switch threshold | ≥ 1500 µs selects stabilize | event detector |
| PID integrator and output limits | 0.2 and 1.0 | Stabilize law |
| `PARAM_VALUE` rate during a list | 10 per s | telemetry |
| MAVLink component id | 1 | radio driver |
| Airspeed zero samples | 50 | MS4525DO driver |
| Rangefinder data timeout | 1000 ms | VL53L1X driver |
| Rangefinder XSHUT pin | 32 | VL53L1X driver |
| I2C addresses | 0x4A, 0x77, 0x28, 0x29 | drivers |

From: [event_detector.h](../cpp/src/state_machine/event_detector.h), [events.rs](../rust/autopilot/src/modes/events.rs), [telemetry.h](../cpp/src/services/telemetry.h), [telemetry/mod.rs](../rust/autopilot/src/services/telemetry/mod.rs), [mavlink_radio.h](../cpp/src/drivers/radio/mavlink_radio.h), [ms4525do.h](../cpp/src/drivers/ms4525do/ms4525do.h), [vl53l1x.h](../cpp/src/drivers/vl53l1x/vl53l1x.h)

## How values are set and stored

| Path | What happens |
|---|---|
| Console `set <name> <value>` | Checked, stored, and logged as `#param_set` |
| Console `get <name>`, `params [prefix]` | Print `#param` lines |
| Console `save` | The SD task writes all values to `PARAMS.TXT` |
| `PARAMS.TXT` at boot | One `name=value` per line. `#` starts a comment. Bad lines give a `#warn` line. |
| MAVLink `PARAM_SET` | Same checks. The reply is the value in effect. Not logged as `#param_set`. |

From: [params.cpp](../cpp/src/core/params.cpp), [params/mod.rs](../rust/autopilot/src/core/params/mod.rs), [console.cpp](../cpp/src/services/console.cpp), [console/mod.rs](../rust/autopilot/src/services/console/mod.rs)

Checks on every set: the value must be finite and inside the range, else it is refused. Integer parameters are rounded to the nearest whole number. Names are at most 16 characters. The C++ registry holds at most 192 parameters.

How a live change reaches the code differs. C++ registers a pointer to each config field, so the driver sees the new value at once. Rust keeps one settings store with a generation counter. Each task copies the settings when the counter changes and passes them to its drivers.
