# Control

What happens in every control cycle, from sensor samples to servo pulses, and the rules for arming, modes and
failsafe. The Rust and C++ versions do the same thing unless this page says otherwise.

**What has been tested:** the flight firmware has only run disarmed on the breadboard. Arming, the modes and
failsafe have run in the [unit tests](../rust/docs/TESTING.md), never with a servo, an ESC or an airframe.

## One cycle

The control task runs these stages `sys.loop_hz` times a second (100 by default).

```mermaid
flowchart LR
  I["samples and sticks"] --> E["estimator"] --> V["events"] --> M["flight state"] --> K["control law"] --> X["mixer"] --> P["servo pulses"]
```

| Stage | What comes out | Rust, in `rust/autopilot/src/` | C++, in `cpp/src/` |
|---|---|---|---|
| Estimator | attitude, rates, altitude, airspeed, position | `estimation/ahrs/` | `algorithms/estimator.cpp` |
| Events | what changed: sensors, radio, switches | `modes/events.rs` | `state_machine/event_detector.cpp` |
| Flight state | the state, and which control law runs | `modes/rules.rs` | `state_machine/flight_rules.cpp` |
| Sticks | roll, pitch, yaw from -1 to 1, throttle from 0 to 1 | `control/sticks/` | `algorithms/controller.cpp` |
| Control law | the same four values, as commands | `control/laws/` | `algorithms/controller.cpp` |
| Mixer | one pulse width per output | `control/mixer/`, `outputs/` | `algorithms/mixer.cpp` |

The whole cycle is one function with no hardware in it: `Autopilot::step()` in Rust
(`rust/autopilot/src/app/autopilot.rs`) and `FlightCore::step()` in C++ (`cpp/src/app/flight_core.cpp`).

## Estimator

It uses the attitude the BNO085 computes itself. There is no filter of our own.

- **Attitude and rates** are turned by `est.mount_roll`, `est.mount_pitch` and `est.mount_yaw`, for a board that
  isn't mounted straight.
- **Altitude** comes from the barometer, in meters above where the vehicle was last armed (or switched on).
- **Airspeed** is the sensor's value.
- **GPS** counts as valid with a fix and at least `est.gps_min_sats` satellites.

### Directions, not checked yet

Nobody has turned the board by hand and compared the signs. Going by the BNO085 datasheet, with the sensor's x axis
forward and z up, they should be:

| Value | Positive means | MAVLink expects |
|---|---|---|
| roll | right side down | the same |
| pitch | nose **down** | nose up |
| yaw | turning **left**, 0 is east | turning right, 0 is north |

The firmware sends these values to the ground station as they are, so pitch and heading are probably wrong there.
Check the signs before flying, and fix them in the telemetry code if this table is right.

## Arming, modes and failsafe

```mermaid
stateDiagram-v2
  [*] --> preflight
  preflight --> disarmed: sensors ready
  disarmed --> preflight: sensors lost
  disarmed --> manual: arm
  manual --> disarmed: disarm
  manual --> stabilize: mode switch up
  stabilize --> manual: mode switch down
  stabilize --> disarmed: disarm
  manual --> failsafe: radio lost
  stabilize --> failsafe: radio lost
  failsafe --> manual: radio back
  failsafe --> disarmed: disarm
```

| State | Servo outputs |
|---|---|
| preflight, disarmed | each output holds its `outN.disarm` value |
| manual | sticks straight to the outputs |
| stabilize | roll and pitch sticks set an angle, PID loops hold it |
| failsafe | throttle 0, surfaces centered |

| To | It needs |
|---|---|
| arm | sensors ready, the radio, and the throttle low |
| disarm | the throttle low, except in failsafe |
| stay in stabilize | a working IMU. Without it, it drops to manual. |

**Sensors ready** means the IMU and barometer are ok, plus the airspeed sensor if `sys.req_air` is 1 (the default)
and a GPS fix if `sys.req_gps` is 1. **Throttle low** is `rc.thr_low_us` or less. **Radio lost** is no stick data
for `rc.timeout_ms`.

### The arm switch

It's channel `rc.arm_ch` (5 by default). Up is 1700 µs or more, down is 1300 µs or less.

- **Moving it up arms.** It has to be seen down first. If it's already up at power-on, or when the radio comes back,
  flip it down and up again.
- **Down means disarm.** That includes moving it down while the radio was lost: the vehicle disarms when the radio
  comes back. With the throttle up a disarm is refused, and it goes through as soon as the throttle is down.

Two other ways to arm or disarm go through the same rules: `arm` and `disarm` on the USB console, only with
`sys.console_arm 1`, and the arm command from a ground station. **`sys.console_arm` doesn't block the ground station.**

### Things to know

- The mode switch is channel `rc.mode_ch` (6 by default). 1500 µs or more is stabilize.
- After a failsafe the vehicle goes back to manual or stabilize as soon as the radio is back, with the throttle where
  the stick is.
- Losing any other sensor in the air doesn't change the state. The control laws don't need it.
- In failsafe, outputs set to copy an RC channel keep the last value they got.
- Every state change, and every refused arm or disarm, is a `state` line in the log.

## Control laws

**Sticks:** `(µs - 1500) / 500` for roll, pitch and yaw, and `(µs - 1000) / 1000` for throttle.

**Manual** passes them on. **Stabilize** passes yaw and throttle on, and runs one PID each for roll and pitch:

```
target   = stick * stab.max_roll (45 degrees), or stab.max_pitch (25 degrees)
error    = target - measured angle                                  in radians
integral = clamp(integral + ki * error * dt, -0.2, 0.2)
output   = clamp(kp * error + integral - kd * gyro_rate, -1, 1)
```

The gains are `stab.roll_kp`, `stab.roll_ki`, `stab.roll_kd` and the same for pitch. **The defaults (0.8, 0.1, 0.05)
are placeholders.** Nobody has tuned them.

## Servo outputs

There are 12 outputs, on pins 2, 3, 4, 5, 6, 15, 22, 23, 28, 29, 36 and 37. Each one does what its `outN.func` says:

| `outN.func` | Output | Value |
|---|---|---|
| 0 | off, no pulses | |
| 1, 2, 4 | aileron, elevator, rudder | roll, pitch, yaw |
| 3 | throttle | throttle |
| 5, 6 | left and right elevon | pitch + roll, pitch - roll |
| 7, 8 | left and right V-tail | pitch + yaw, pitch - yaw |
| 11 to 18 | copy of RC channel 1 to 8 | |

By default outputs 1 to 4 are aileron, elevator, throttle and rudder, and **5 to 12 are off**.

- A surface goes from `outN.min` through `outN.trim` to `outN.max` (1000, 1500 and 2000 µs). Throttle goes from
  `outN.min` to `outN.max`. `outN.rev 1` reverses it (C++ ignores that for throttle).
- While disarmed an output holds `outN.disarm`: 1000 µs for the throttle, 1500 µs for the surfaces. 0 means no pulses.
- All outputs share one frame rate, `pwm.rate_hz` (50 Hz).

**Not tested.** No servo, ESC or scope has been connected to any output. The Teensy timed its own 1000 µs pulse on
pin 2, and the log shows the right values for outputs 1 to 4 while disarmed. Still to check: the pulses on the other
11 pins, which way each surface moves, and the throttle with a real ESC. **Keep the props off until that's done.**
How to start: [BENCH_TESTING.md](BENCH_TESTING.md#servo-outputs).

If the Rust firmware crashes, it pulls every servo pin low and restarts the board. The C++ version doesn't have that.
