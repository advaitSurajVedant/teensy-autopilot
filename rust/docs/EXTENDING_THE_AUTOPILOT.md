# Changing one part without redesigning the autopilot

Start with README's data-flow diagram and docs/PARTS.md. The current layout already separates hardware from algorithms; keep a part's implementation and tests together. Build a small bench for a new device before adding it to flight.

## Find the owner

| Desired change | Main file or folder | Verification |
|---|---|---|
| Sensor protocol or conversion | autopilot/src/drivers/<device>/mod.rs | tests.rs: golden bytes, status, timeout, restart, config changes |
| Pins/UART assignment | firmware/src/board.rs and platform/uart.rs IRQ mapping | board transport test; check pin conflicts |
| Sensor integration | firmware/src/flight/tasks/sensors.rs | register config, device health, sample publication and schema; see ADDING_A_PERIPHERAL.md |
| Estimation algorithm | autopilot/src/estimation/ and FlightEstimator alias in app/autopilot.rs | deterministic sample replay, stale/missing samples |
| Control algorithm | autopilot/src/control/ and FlightControl alias in app/autopilot.rs | existing Control trait, saturation, reset, failsafe and full app tests |
| Surface allocation | control/mixer/ | map each axis independently; output calibration stays in outputs/ |
| Flight boot/arming/state transitions | modes/events.rs, rules.rs, machine.rs | event generation separately from guard/transition tests |
| Peripheral boot timing | that driver's Step enum and begin/poll | fake time, delayed readiness, stuck peripheral, restart midway |
| MCU startup/USB/interrupts | firmware/src/bin/*.rs, board.rs, platform/ | real reset/upload/hello and clock tests; unrelated to FlightState::Boot |
| Sensor sample rate | device Config and configure/poll | measure fresh samples, not just poll calls |
| Control rate | sys.loop_hz, flight/tasks/control.rs | timing, deadline count, algorithm dt dependence |
| UART service interval | flight/tasks/radio.rs or gps.rs | byte budget and buffer overflow under bursts |
| Telemetry rate | services/telemetry/ (`tel.*`) | link throughput and TX drops; baud is not RF throughput |
| USB/SD log rate | flight/settings.rs, logging.rs, tasks/console.rs and sd.rs | schema, queue pressure, dropped lines, worst SD latency |
| New setting | Config + impl_params! in the owning part | bounds, defaults and LIVE/RESTART/REBOOT behavior |

## Keep these boundaries explicit

A bus owner schedules transactions. A driver decodes bytes and publishes a timestamped sample. Estimation consumes samples; it does not call I2C. Control consumes vehicle state/pilot input; it does not write GPIO. Outputs apply calibration and disarmed values. Logging observes those stages and must not be required for them to operate.

Drivers have bounded poll steps, but the platform I2C transfers are synchronous and take time. Start hardware conversion deadlines after the command has actually completed. A configuration change may invalidate calibration or partial protocol state: test that directly. Polling faster does not guarantee new physical samples. Health from a live receiver does not imply fresh handset control; RC freshness remains a separate signal.

There are three different boot concerns: hardware initialization, a peripheral's reset/configure/readiness sequence, and the flight mode Boot -> Preflight -> Disarmed. Do not solve a slow sensor by weakening flight readiness guards. Change events.rs for event timing, rules.rs for transition policy, and the driver for sensor startup. Current throttle/arming policy stays unchanged.

## Incremental restructuring plan

These are proposed follow-up changes, not claims of a completed rewrite:

1. **Device registration:** sensors.rs repeats names, configs, health slots and publish routing. Introduce a small typed registration helper after a fifth I2C device is added; keep sample publication explicit. Acceptance: duplicate addresses still fail, all device health names stay stable, same scheduling tests pass.
2. **MAVLink codec:** radio/mavlink.rs contains framing and message layouts. Split into framing.rs and messages.rs behind the same module exports once protocol coverage grows. Keep radio/mod.rs as lifecycle and RC policy; keep all part tests in tests.rs. Acceptance: byte-for-byte C golden frames and signed/oversized/fragmented input regressions unchanged.
3. **Configuration effects:** centralize LIVE/RESTART/REBOOT handling rather than duplicating interpretation in console/task code. Separate settings from driver session state. Acceptance: changing unrelated logging settings cannot reset sensor calibration; restart clears partial input and freshness.
4. **Bench plans:** tools/bench_plans.py can become one module per device with a small registry. Keep stable CLI names and a test asserting unique plan IDs and required evidence. Avoid moving reports or changing thresholds during this mechanical split.
5. **Logging:** separate schema definitions, routing and storage policy if logging.rs grows. Version schema changes explicitly; keep raw captures usable by reports. Add a bounded queue-pressure test before adding a new sink.
6. **Boot diagnostics:** expose driver startup state and transition reason alongside health without moving policy into platform code. Acceptance: every failed readiness step names the device, stage and timeout; no new blocking waits.

Make one structural change per commit with passing PC tests and the relevant board/bench rerun. Keep public paths stable through re-exports when practical. Avoid a generic plugin framework that hides a five-line sensor integration behind macros: explicit wiring is useful on a small no_std target.

## New contributor checklist

1. Identify protocol, voltage, address/pins, units and sample-validity rules from the actual part.
2. Add decode/encode fixtures independent of the driver. Include wrong status, partial data, missing device and recovery.
3. Implement a bounded driver in its own folder and list its cases in ALL_TESTS.
4. Add the single-device bench and documented configurations before flight integration.
5. Add schema and explicit typed sample routing; expose parameters next to their owner.
6. Run PC tests, build, board logic, then physical tests. Reports must distinguish software simulation, electrical transport, RF round trips and calibrated measurement accuracy.

For the radio and the airspeed sensor see [RADIO_AIRSPEED_BRINGUP.md](RADIO_AIRSPEED_BRINGUP.md).
