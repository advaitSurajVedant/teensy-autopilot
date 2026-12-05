# Architecture

## Data flow

```
 BNO085 ─┐
 MS5611 ─┤ sensors task (owns Wire) ──┐
 MS4525 ─┤                            │ Mailbox<Sample> (latest value)
 VL53L1X┘                             ▼
 GPS ───── gps task (owns Serial2) ──► control task ── FlightCore::step() ──► ServoOutputs (12 ch)
 ELRS ──── radio task (owns Serial1) ─►   (sys.loop_hz)    │
             ▲  telemetry, params,        │                ▼
             │  arm/disarm requests ──────┘        Mailbox<VehicleState/ControlStatus>
             └──────────────────────────────────────────────┘
 every task ──► log lines ──► usb task (console + USB)  and  sd task (LOGnnnn.CSV)
```

`FlightCore::step()` (src/app/flight_core.cpp) is the whole control pipeline, with no RTOS:

```
SensorInputs ─► Estimator ─► EventDetector ─► StateMachine ─► Controller ─► Mixer ─► pulses
                (attitude,     (edges: arm       (table in       (per state)   (outN.* params)
                 altitude,      switch, RC lost,  flight_rules)
                 airspeed)      sensors ready)
```

Because it has no RTOS or hardware in it, the unit tests run the same code the aircraft runs.

## Rules that keep it modular

1. **One owner per bus.** Wire belongs to the sensors task, Serial2 to gps, Serial1 to
   radio, USB to the usb task, the SD card to the sd task, the servo outputs to control.
   A driver is only ever called from its owner, so drivers need no locks.
2. **Drivers never block for long.** Multi-step sequences (resets, conversions) are small
   state machines that continue on the next `poll()`. (Exception: Adafruit's BNO085
   init blocks a few hundred ms. It only runs at startup or after the sensor went silent.)
3. **Drivers know nothing else.** They take `now_ms` and publish samples. They never call
   the logger, the RTOS or other drivers, so the same driver runs in the bench firmware,
   the flight firmware and the unit tests.
4. **Tasks share copies, not pointers.** `Mailbox<T>` holds the latest value; readers get a
   copy. Requests (arm/disarm) go through a `Fifo`. Log lines go through `LineBuffer`.
5. **Everything tunable is a parameter.** It has one name, used by the console, MAVLink
   and PARAMS.TXT. Defaults live in each module's `Config` struct.

## Health

Every device has the same `Health`: `off → starting → ok ⇄ stale`, plus `fault`
when errors repeat. The MS5611 driver resets its chip after 5 errors in a row; the BNO085 and VL53L1X drivers start again when data stops; the MS4525DO and radio drivers only report `fault` and keep reading ([DRIVERS.md](../../docs/DRIVERS.md)). So unplugging
and replugging a sensor recovers without a reboot. Once a second the usb task logs
`health,<t>,<device>,<state>,<ok>,<errors>,<rate_hz>` for every device.

## State machine

`src/state_machine/flight_rules.cpp`:

```
boot ─► preflight ─(sensors ready)─► disarmed ─(arm switch flipped up, throttle low, RC ok)─► manual
                   ◄─(sensors lost)─          ◄─(disarm, throttle low)────────────────────── manual/stabilize
manual ⇄ stabilize   (mode switch; stabilize needs a healthy AHRS, drops to manual if it fails)
manual/stabilize ─(RC lost)─► failsafe (throttle cut, surfaces neutral) ─(RC back)─► manual
```

The arm switch has to be *moved* to arm. If it's already up at power-on, or after RC
comes back, the pilot has to flip it down and up again. Arm/disarm from a ground station
or the console (`sys.console_arm 1`) goes through the same guards.

## Log format

One line per sample, the same on USB and SD by default. This example is C++; the Rust version writes time as `t_us` and has a few extra lines ([LOG_FORMAT.md](../../docs/LOG_FORMAT.md)):

```
#schema,baro,t_ms,pressure_pa,temp_c      column names (printed at start and on "schema")
baro,123456,101325.4,22.15                data
health,124000,baro,ok,8123,0,90.0         once a second per device
#param_set,130000,baro.osr,256            every console set, timestamped
state,140000,disarmed,arm,manual,ok       every state change (or refused arm/disarm)
```

## FreeRTOS

FreeRTOS comes from [freertos-teensy](https://github.com/tsandmann/freertos-teensy),
pinned in platformio.ini. All tasks, queues and stacks are static (no heap).
`tasks` on the console prints each task's free stack.

See also: [CONTROL.md](../../docs/CONTROL.md), [PARAMETERS.md](../../docs/PARAMETERS.md), [LOG_FORMAT.md](../../docs/LOG_FORMAT.md), [TASKS.md](../../docs/TASKS.md), [DRIVERS.md](../../docs/DRIVERS.md).
