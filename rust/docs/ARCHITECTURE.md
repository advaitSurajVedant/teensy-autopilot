# Architecture

## Data flow

```
 BNO085 ─┐
 MS5611 ─┤ sensors task (owns LPI2C1) ──┐
 MS4525 ─┤                            │ #[shared] inputs (latest value)
 VL53L1X┘                             ▼
 GPS ───── gps task (owns LPUART6) ──► control task ── FlightCore::step() ──► servo_pwm (12 ch)
 ELRS ──── radio task (owns LPUART4) ─►   (sys.loop_hz)    │
             ▲  telemetry, params,        │                ▼
             │  arm/disarm requests ──────┘        #[shared] vehicle
             └──────────────────────────────────────────────┘
 every task ──► log lines ──► console task (USB)  and  sd task (LOGnnnn.CSV)
```

`FlightCore::step()` (autopilot/src/flight_core.rs) is the whole control pipeline, with no RTOS:

```
SensorInputs ─► Estimator ─► EventDetector ─► StateMachine ─► Controller ─► Mixer ─► pulses
                (attitude,     (edges: arm       (table in       (per state)   (outN.* params)
                 altitude,      switch, RC lost,  flight_rules)
                 airspeed)      sensors ready)
```

Because it has no RTOS or hardware in it, the unit tests run the same code the aircraft runs.

## Rules that keep it modular

1. **One owner per bus.** The I2C bus is a `#[local]` resource of the sensors task, the GPS
   UART of gps, the radio UART of radio, the SD card of sd_task. A driver is only ever
   called from its owner, so drivers need no locks.
2. **Drivers never block for long.** Multi-step sequences (resets, conversions) are small
   state machines that continue on the next `poll()`.
3. **Drivers know nothing else.** They take `now_ms` and publish samples. They never call
   the logger, RTIC or other drivers, so the same driver runs in the bench firmware,
   the flight firmware and the unit tests.
4. **Tasks share copies, not references.** `#[shared]` resources hold the latest values;
   tasks lock briefly and copy. Requests (arm/disarm) go through a `Deque<Event>`. Log lines
   go through `LogRouter` (byte queues for USB and SD).
5. **`autopilot` has no hardware in it.** It's a `no_std` library: drivers take an
   `embedded_hal::i2c::I2c` or a `ByteStream`, so the same code runs on the Teensy and in
   `cargo test`. Everything Teensy-specific is in `firmware/src/platform/` and `board.rs`.
6. **Everything tunable is a parameter.** It has one name, used by the console, MAVLink
   and PARAMS.TXT. Defaults live in each module's `Config` struct
   (`impl_params!` gives each field its name, range and help text).

## Health

Every device has the same `Health`: `off → starting → ok ⇄ stale`, plus `fault`
when errors repeat. Drivers restart their own device after repeated errors, so unplugging
and replugging a sensor recovers without a reboot. Once a second the console task logs
`health,<t>,<device>,<state>,<ok>,<errors>,<rate_hz>` for every device.

## State machine

`autopilot/src/state_machine/flight_rules.rs`:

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

One line per sample, the same on USB and SD, in both branches:

```
#schema,baro,t_ms,pressure_pa,temp_c      column names (printed at start and on "schema")
baro,123456,101325.4,22.15                data
health,124000,baro,ok,8123,0,90.0         once a second per device
#param_set,130000,baro.osr,256            every config change, timestamped
state,140000,disarmed,arm,manual,ok       every state change (or refused arm/disarm)
```

## RTIC

No homemade RTOS: [RTIC 2](https://rtic.rs) schedules tasks on interrupt priorities and
proves at compile time that shared resources are locked correctly (no deadlocks, no data
races). Task table and priorities: top of `firmware/src/bin/flight.rs`. Time comes from
GPT2 (1 µs, extended to 64 bit); task delays use SysTick (`rtic-monotonics`).

Hardware layer (`firmware/src/platform/`):

| File | What |
|---|---|
| `i2c.rs` | LPI2C1 at 100/400 kHz with stuck-bus recovery |
| `uart.rs` | interrupt-driven RX/TX ring buffers for the GPS and radio |
| `usb.rs` | USB CDC serial (shows up as a Teensy serial port); opening it at 134 baud reboots into the bootloader, so `pio run -t upload` works without the button |
| `servo_pwm.rs` | 12 servo outputs on any pins: PIT-timed edges from `FrameScheduler` |
| `sd.rs` | microSD over SPI (bit-banged on the SDIO pins) + FAT via `embedded-sdmmc` |
| `clock.rs` | `now_ms()` / `now_us()` |
