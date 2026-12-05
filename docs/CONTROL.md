# Control cycle

This page answers: what happens in one control cycle, from sensor samples to servo pulses, and which rules decide arming, modes and failsafe.

Checked against the code on 2026-12-05. It holds for both versions unless a row says C++ or Rust.

## Terms

| Term | Meaning here |
|---|---|
| AHRS | Attitude and heading reference system. Here the BNO085 IMU, which runs its own sensor fusion and reports a quaternion. |
| RC | Radio control. The pilot's stick and switch positions, 8 channels in µs, received over MAVLink `RC_CHANNELS_OVERRIDE`. |
| PWM | Pulse-width modulation. A servo or ESC reads the pulse width, normally 1000 to 2000 µs. |
| Failsafe | The state entered when RC is lost while armed. Throttle 0, surfaces centered. |
| Mixer | The stage that turns roll, pitch, yaw and throttle demands into one value per output channel. |
| Guard | A condition a transition needs. If it is false, the transition is refused. |

From: [flight_rules.cpp](../cpp/src/state_machine/flight_rules.cpp), [rules.rs](../rust/autopilot/src/modes/rules.rs), [bno085.h](../cpp/src/drivers/bno085/bno085.h), [mixer.cpp](../cpp/src/algorithms/mixer.cpp)

## The stages in order

One call to `FlightCore::step` (C++) or `Autopilot::step` (Rust) runs these stages. The control task calls it every `1/sys.loop_hz`, default 100 Hz.

```mermaid
flowchart LR
  I["sensor and RC inputs"] --> E["estimator"] --> V["event detector"] --> M["state machine"] --> S["sticks"] --> K["control law"] --> X["mixer"] --> O["outputs"]
```

| # | Stage | Input | Output | C++ | Rust |
|---|---|---|---|---|---|
| 1 | Inputs | latest sample of each sensor, latest RC sample | `SensorInputs`, RC sample and its age | [flight_main.cpp](../cpp/src/app/flight_main.cpp) | [io.rs](../rust/firmware/src/flight/io.rs) |
| 2 | Estimator | sensor samples | attitude, rates, altitude, airspeed, GPS | [estimator.cpp](../cpp/src/algorithms/estimator.cpp) | [ahrs/mod.rs](../rust/autopilot/src/estimation/ahrs/mod.rs) |
| 3 | Event detector | RC, sensor readiness, queued requests | up to 8 events and the guard conditions | [event_detector.cpp](../cpp/src/state_machine/event_detector.cpp) | [events.rs](../rust/autopilot/src/modes/events.rs) |
| 4 | State machine | events, conditions | flight state, outputs armed or not, control law | [state_machine.cpp](../cpp/src/state_machine/state_machine.cpp), [flight_rules.cpp](../cpp/src/state_machine/flight_rules.cpp) | [machine.rs](../rust/autopilot/src/modes/machine.rs), [rules.rs](../rust/autopilot/src/modes/rules.rs) |
| 5 | Sticks | RC channels in µs | roll, pitch, yaw in -1..1, throttle in 0..1 | [controller.cpp](../cpp/src/algorithms/controller.cpp) `pilot_from_rc` | [sticks/mod.rs](../rust/autopilot/src/control/sticks/mod.rs) |
| 6 | Control law | vehicle state, sticks, dt | roll, pitch, yaw, throttle demand | [controller.h](../cpp/src/algorithms/controller.h), [pid.h](../cpp/src/algorithms/pid.h) | [laws/](../rust/autopilot/src/control/laws/mod.rs), [pid/mod.rs](../rust/autopilot/src/control/pid/mod.rs) |
| 7 | Mixer | demand, raw RC | one pulse width per channel, 12 channels | [mixer.cpp](../cpp/src/algorithms/mixer.cpp) | [mixer/mod.rs](../rust/autopilot/src/control/mixer/mod.rs), [outputs/mod.rs](../rust/autopilot/src/outputs/mod.rs) |
| 8 | Outputs | pulse widths | pulses on 12 pins | [servo_outputs.cpp](../cpp/src/drivers/servo/servo_outputs.cpp) | [servo_pwm/mod.rs](../rust/firmware/src/platform/servo_pwm/mod.rs) |

From: [flight_core.cpp](../cpp/src/app/flight_core.cpp), [autopilot.rs](../rust/autopilot/src/app/autopilot.rs)

`dt` is the time since the previous step. It is 0 on the first step. C++ computes it from `millis()`, so it has 1 ms resolution. Rust uses a `Duration` from its µs clock.

## 1. Inputs

| Input | C++ "ok" means | Rust "ok" means |
|---|---|---|
| imu, baro, airspeed, range, gps | a sample exists in the mailbox and the driver's health is ok | the sensors task sets the flag from the driver's health |
| baro fresh | same as baro ok, every cycle | a new baro sample arrived since the last cycle; control clears it after reading |
| RC age | `now - rc.t_ms`, or 0xFFFFFFFF ms if no RC was ever received | `now - rc.t`, or no RC at all |

From: [flight_main.cpp](../cpp/src/app/flight_main.cpp), [io.rs](../rust/firmware/src/flight/io.rs), [control.rs](../rust/firmware/src/flight/tasks/control.rs)

## 2. Estimator

The estimator trusts the BNO085's own fusion. It does not run a filter of its own.

| Output | How |
|---|---|
| Mount rotation | quaternion from `est.mount_roll`, `est.mount_pitch`, `est.mount_yaw` in degrees |
| Attitude | `q_body = q_sensor × mount⁻¹`, then a ZYX conversion to roll, pitch, yaw in rad. Pitch input to `asin` is clamped to ±1. |
| Rates p, q, r | gyro vector rotated as `mount × v × mount⁻¹`, rad/s |
| attitude_valid | imu ok |
| Altitude | `44330 × (1 − (p / p_ref)^0.1902949)` m. `p_ref` is the first fresh baro sample after boot or after arming. Updated only on a fresh sample. |
| altitude_valid | baro ok |
| Airspeed | copied from the airspeed sample when airspeed is ok |
| gps_valid | gps ok, fix > 0 and satellites ≥ `est.gps_min_sats` (default 6). Position, speed and course are copied only then. |

From: [estimator.cpp](../cpp/src/algorithms/estimator.cpp), [ahrs/mod.rs](../rust/autopilot/src/estimation/ahrs/mod.rs)

Arming resets `p_ref`, so altitude 0 is the height where the vehicle armed. C++ calls `reset_altitude_reference()` when the state changes from disarmed to an armed state. Rust calls `on_arm()` when the state becomes armed after a cycle in which it was not.

## 3. Event detector

The detector turns RC and sensor status into events. It also computes the guard conditions.

| Condition | Definition |
|---|---|
| sensors_ready | imu ok and baro ok and (`sys.req_air` = 0 or airspeed ok) and (`sys.req_gps` = 0 or gps_valid) |
| attitude_ok | imu ok |
| rc_ok | RC age ≤ `rc.timeout_ms` (default 500 ms). No RC ever received means not ok. |
| throttle_low | rc_ok and throttle channel `rc.thr_ch` ≤ `rc.thr_low_us` (default 1100 µs) |

From: [flight_core.cpp](../cpp/src/app/flight_core.cpp), [event_detector.cpp](../cpp/src/state_machine/event_detector.cpp), [events.rs](../rust/autopilot/src/modes/events.rs)

Events are emitted in this order, at most 8 per cycle:

| Order | Event | When |
|---|---|---|
| 1 | BootDone | first cycle only |
| 2 | SensorsReady or SensorsLost | when sensors_ready changes |
| 3 | RcRestored or RcLost | when rc_ok changes. RcLost also sets the arm switch state to unknown. |
| 4 | DisarmRequest | rc_ok, arm channel `rc.arm_ch` ≤ 1300 µs, and the switch was last seen high. The switch is then recorded as low. |
| 4 | ArmRequest | rc_ok, arm channel ≥ 1700 µs, and the switch was last seen low. The switch is then recorded as high. |
| 5 | SelectStabilize or SelectManual | every cycle while rc_ok. Mode channel `rc.mode_ch` ≥ 1500 µs gives SelectStabilize. |
| 6 | queued requests | ArmRequest or DisarmRequest from the console or a MAVLink command |

From: [event_detector.cpp](../cpp/src/state_machine/event_detector.cpp), [events.rs](../rust/autopilot/src/modes/events.rs), [flight_core.cpp](../cpp/src/app/flight_core.cpp)

If the arm switch is already high when it is first seen, or after RC returns, the state stays unknown. The pilot must move the switch low and then high to arm. Between 1300 and 1700 µs nothing changes. The 1300, 1700 and 1500 µs thresholds are fixed in code, not parameters. A refused disarm is not retried, because the switch is already recorded as low.

## 4. State machine

The rules are a table. The C++ and Rust tables have the same rows in the same order.

| State | Outputs armed | Control law |
|---|---|---|
| boot | no | none |
| preflight | no | none |
| disarmed | no | none |
| manual | yes | Manual |
| stabilize | yes | Stabilize |
| failsafe | yes | Failsafe |

From: [flight_rules.cpp](../cpp/src/state_machine/flight_rules.cpp), [rules.rs](../rust/autopilot/src/modes/rules.rs)

```mermaid
stateDiagram-v2
  [*] --> boot
  boot --> preflight: BootDone
  preflight --> disarmed: SensorsReady
  disarmed --> preflight: SensorsLost
  disarmed --> manual: ArmRequest if can_arm
  manual --> stabilize: SelectStabilize if attitude_ok
  stabilize --> manual: SelectManual
  stabilize --> manual: SensorsLost
  manual --> disarmed: DisarmRequest if throttle_low
  stabilize --> disarmed: DisarmRequest if throttle_low
  failsafe --> disarmed: DisarmRequest
  manual --> failsafe: RcLost
  stabilize --> failsafe: RcLost
  failsafe --> manual: RcRestored
```

Full transition table, in table order. The table has no action column. The actions are the same for every change and are listed below the table.

| # | From | Event | Guard | To |
|---|---|---|---|---|
| 1 | boot | BootDone | none | preflight |
| 2 | preflight | SensorsReady | none | disarmed |
| 3 | disarmed | SensorsLost | none | preflight |
| 4 | disarmed | ArmRequest | can_arm | manual |
| 5 | manual | SelectStabilize | attitude_ok | stabilize |
| 6 | stabilize | SelectManual | none | manual |
| 7 | stabilize | SensorsLost | none | manual |
| 8 | manual | DisarmRequest | throttle_low | disarmed |
| 9 | stabilize | DisarmRequest | throttle_low | disarmed |
| 10 | failsafe | DisarmRequest | none | disarmed |
| 11 | manual | RcLost | none | failsafe |
| 12 | stabilize | RcLost | none | failsafe |
| 13 | failsafe | RcRestored | none | manual |

From: [flight_rules.cpp](../cpp/src/state_machine/flight_rules.cpp), [rules.rs](../rust/autopilot/src/modes/rules.rs)

| Guard | Definition |
|---|---|
| can_arm | sensors_ready and rc_ok and throttle_low |
| attitude_ok | imu ok |
| throttle_low | rc_ok and throttle channel ≤ `rc.thr_low_us` |

From: [flight_rules.cpp](../cpp/src/state_machine/flight_rules.cpp), [rules.rs](../rust/autopilot/src/modes/rules.rs)

How an event is handled:

| Step | Rule |
|---|---|
| Match | Rows are checked in table order. A row matches when the event and the from-state match. |
| Already there | A row whose target is the current state is skipped. |
| Guard false | The row is refused, `last_rejected` is set, and the search goes on to later rows. |
| First match wins | The first row whose guard passes changes the state. |
| No row | Nothing happens and nothing is logged. Example: SelectStabilize while disarmed. |

From: [state_machine.cpp](../cpp/src/state_machine/state_machine.cpp), [machine.rs](../rust/autopilot/src/modes/machine.rs)

Actions on a change:

| Action | C++ | Rust |
|---|---|---|
| Log a `state` line | every change, and every refused ArmRequest or DisarmRequest. At most 4 per cycle. | same |
| Reset the control law | `reset()` on the new state's controller. Only Stabilize has state to clear: its two PID integrators and last outputs. | the law is reset when the control mode changes. Only Stabilize clears its PIDs. |
| Reset altitude reference | when the state changes from disarmed to an armed state | when the state becomes armed after not being armed |

From: [flight_core.cpp](../cpp/src/app/flight_core.cpp), [autopilot.rs](../rust/autopilot/src/app/autopilot.rs), [layered/mod.rs](../rust/autopilot/src/control/layered/mod.rs), [laws/mod.rs](../rust/autopilot/src/control/laws/mod.rs)

### Arming and failsafe

| Situation | Result |
|---|---|
| Arm switch low then high, sensors ready, RC ok, throttle low | disarmed → manual |
| Same, but throttle above `rc.thr_low_us` or a required sensor missing | refused, logged as `state,...,arm,...,refused` |
| Console `arm` or `disarm` | queued as ArmRequest or DisarmRequest only if `sys.console_arm` = 1, else refused with `#error`. Same guards. |
| MAVLink `COMMAND_LONG` 400 | queued as ArmRequest if param1 > 0.5, else DisarmRequest. No `sys.console_arm` check. Same guards. |
| RC lost for longer than `rc.timeout_ms` while armed | failsafe. Throttle 0, surfaces at trim. |
| RC back while in failsafe | manual. The mode event in the same cycle comes after RcRestored, so with the mode switch high the state moves on to stabilize in that cycle if attitude_ok. |
| Disarm in failsafe | allowed without a throttle check. The arm switch is ignored while RC is lost, so only the console or a MAVLink command can send it. |
| IMU lost in stabilize | manual |
| Sensors lost while disarmed | preflight |
| Sensors lost in manual | no change |

From: [flight_rules.cpp](../cpp/src/state_machine/flight_rules.cpp), [rules.rs](../rust/autopilot/src/modes/rules.rs), [flight_main.cpp](../cpp/src/app/flight_main.cpp), [commands.rs](../rust/firmware/src/flight/commands.rs), [telemetry.cpp](../cpp/src/services/telemetry.cpp), [telemetry/mod.rs](../rust/autopilot/src/services/telemetry/mod.rs)

## 5. Sticks

| Value | Formula | Range |
|---|---|---|
| roll, pitch, yaw | `(µs − 1500) / 500` | clamped to -1..1 |
| throttle | `(µs − 1000) / 1000` | clamped to 0..1 |

From: [controller.cpp](../cpp/src/algorithms/controller.cpp), [sticks/mod.rs](../rust/autopilot/src/control/sticks/mod.rs)

Channels come from `rc.roll_ch` (1), `rc.pitch_ch` (2), `rc.yaw_ch` (4) and `rc.thr_ch` (3). A channel number outside 1..8 reads as 1500 µs. When rc_ok is false, all four sticks are 0. The raw 8 channels are always copied for RC passthrough outputs.

## 6. Control laws

| Law | roll | pitch | yaw | throttle |
|---|---|---|---|---|
| none | 0 | 0 | 0 | 0 |
| Manual | roll stick | pitch stick | yaw stick | throttle stick |
| Stabilize | PID on roll angle | PID on pitch angle | yaw stick | throttle stick |
| Failsafe | 0 | 0 | 0 | 0 |

From: [controller.h](../cpp/src/algorithms/controller.h), [controller.cpp](../cpp/src/algorithms/controller.cpp), [manual.rs](../rust/autopilot/src/control/laws/manual.rs), [stabilize.rs](../rust/autopilot/src/control/laws/stabilize.rs), [failsafe.rs](../rust/autopilot/src/control/laws/failsafe.rs)

Stabilize targets and PID inputs:

| Axis | Target, rad | Error | Rate term |
|---|---|---|---|
| roll | roll stick × `stab.max_roll` (45°) | target − roll | p, rad/s |
| pitch | pitch stick × `stab.max_pitch` (25°) | target − pitch | q, rad/s |

From: [controller.cpp](../cpp/src/algorithms/controller.cpp), [stabilize.rs](../rust/autopilot/src/control/laws/stabilize.rs)

The PID uses derivative on measurement. The exact form, run once per step:

```
if dt <= 0: return last output
integral = clamp(integral + ki * error * dt, -i_limit, +i_limit)
output   = clamp(kp * error + integral - kd * rate, -out_limit, +out_limit)
```

| Gain | Default | Unit | Parameter |
|---|---|---|---|
| kp | 0.8 | per rad | `stab.roll_kp`, `stab.pitch_kp` |
| ki | 0.1 | per rad·s | `stab.roll_ki`, `stab.pitch_ki` |
| kd | 0.05 | per rad/s | `stab.roll_kd`, `stab.pitch_kd` |
| i_limit | 0.2 | output units | not a parameter |
| out_limit | 1.0 | output units | not a parameter |

From: [pid.h](../cpp/src/algorithms/pid.h), [controller.h](../cpp/src/algorithms/controller.h), [pid/mod.rs](../rust/autopilot/src/control/pid/mod.rs), [stabilize.rs](../rust/autopilot/src/control/laws/stabilize.rs)

The gains are placeholders. They have not been tuned or flown. In C++ the 0.2 and 1.0 limits are set in `StabilizeConfig`; the `PidGains` struct default for `i_limit` is 0.3 but Stabilize does not use it. In Rust the limits are written in `stabilize.rs`.

## 7. Mixer

Each of the 12 output channels has a function, `outN.func`.

| Code | Function | Value | Kind |
|---|---|---|---|
| 0 | none | no pulses | |
| 1 | aileron | roll | surface |
| 2 | elevator | pitch | surface |
| 3 | throttle | throttle 0..1 | range |
| 4 | rudder | yaw | surface |
| 5 | elevon left | pitch + roll | surface |
| 6 | elevon right | pitch − roll | surface |
| 7 | V-tail left | pitch + yaw | surface |
| 8 | V-tail right | pitch − yaw | surface |
| 11 to 18 | RC passthrough of channel 1 to 8 | raw RC µs | pulse |
| 9, 10 | unknown | no pulses when armed | |

From: [mixer.h](../cpp/src/algorithms/mixer.h), [mixer.cpp](../cpp/src/algorithms/mixer.cpp), [mixer/mod.rs](../rust/autopilot/src/control/mixer/mod.rs)

Each channel is calibrated with `outN.min`, `outN.trim`, `outN.max`, `outN.rev` and `outN.disarm`.

| Kind | Pulse, µs |
|---|---|
| surface | `v` clamped to -1..1, negated if rev = 1. `trim + v × (max − trim)` if v ≥ 0, else `trim + v × (trim − min)`. Rounded by adding 0.5. |
| range (throttle) | `min + t × (max − min)`, t clamped to 0..1, rounded |
| pulse (passthrough) | raw RC value clamped to min..max. A raw value of 0, never received, gives trim. |
| not armed | `outN.disarm`. 0 means no pulses. |
| function none | 0, no pulses, armed or not |

From: [mixer.cpp](../cpp/src/algorithms/mixer.cpp), [outputs/mod.rs](../rust/autopilot/src/outputs/mod.rs)

| Channel | Function | min / trim / max | disarm |
|---|---|---|---|
| 1 | aileron | 1000 / 1500 / 2000 µs | 1500 µs |
| 2 | elevator | 1000 / 1500 / 2000 µs | 1500 µs |
| 3 | throttle | 1000 / 1500 / 2000 µs | 1000 µs |
| 4 | rudder | 1000 / 1500 / 2000 µs | 1500 µs |
| 5 to 12 | none | 1000 / 1500 / 2000 µs | 0 |

From: [mixer.cpp](../cpp/src/algorithms/mixer.cpp), [mixer/mod.rs](../rust/autopilot/src/control/mixer/mod.rs), [outputs/mod.rs](../rust/autopilot/src/outputs/mod.rs)

Differences between the versions:

| Case | C++ | Rust |
|---|---|---|
| `outN.rev` on a throttle channel | ignored | reverses: `1 − t` |
| unknown function 9 or 10 while not armed | outputs `outN.disarm` | 0, no pulses |
| code layout | one `Mixer` does function and calibration | `SurfaceMixer` picks the function; `outputs::pulses` applies calibration |

From: [mixer.cpp](../cpp/src/algorithms/mixer.cpp), [mixer/mod.rs](../rust/autopilot/src/control/mixer/mod.rs), [outputs/mod.rs](../rust/autopilot/src/outputs/mod.rs)

In failsafe, passthrough channels keep sending the last RC values that were received, because the raw channels are not cleared when RC is lost.

## 8. Outputs

The control task writes all 12 pulses every cycle. A pulse of 0 turns the channel off.

| Item | C++ | Rust |
|---|---|---|
| Hardware | `analogWrite` at 15-bit resolution, frequency `pwm.rate_hz` | PIT timer interrupt sets and clears pins, frame rate `pwm.rate_hz` clamped to 40..400 Hz |
| Accepted pulse | 500 to 2500 µs. Outside that the write is refused and the previous pulse stays. | same check; pulse also capped at frame length − 100 µs |
| Duty | `us × rate_hz × 32768 / 1e6`, kept below full scale | edge times from the pulse width |
| Frame rate | `pwm.rate_hz`, default 50 Hz, read at boot | same |
| Late cycles | `missed` counts a wake-up more than 2 periods after the last | `missed` counts any cycle that ends after the next deadline; the next cycle starts at once |

From: [servo_outputs.cpp](../cpp/src/drivers/servo/servo_outputs.cpp), [flight_main.cpp](../cpp/src/app/flight_main.cpp), [servo/mod.rs](../rust/autopilot/src/drivers/servo/mod.rs), [servo_pwm/mod.rs](../rust/firmware/src/platform/servo_pwm/mod.rs), [control.rs](../rust/firmware/src/flight/tasks/control.rs)

On a Rust panic the handler drives all servo pins low, then resets the board. See [panic_handler.rs](../rust/firmware/src/panic_handler.rs).
