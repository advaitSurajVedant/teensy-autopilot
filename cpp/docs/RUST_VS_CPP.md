# Rust vs C++ for V0

> **This changed.** The page below is the decision from November 2026, before either version had run on the
> Teensy. Since then the Rust version has run on the breadboard with every sensor, the radio and the SD card, so
> **Rust is the version in use** and C++ is kept as a reference. The reasons below still explain why bring-up
> took the time it did: most of the bugs were in the hardware code written from scratch
> ([what they were](../../rust/docs/TESTING.md#hardware-bring-up-findings)).

**Decision: C++ with FreeRTOS is the primary version for V0. Rust stays as a second version
(`../../rust/`) on RTIC, not on a homemade RTOS.**

## Why C++ for V0

| | C++ / FreeRTOS | Rust (old branch, own RTOS) |
|---|---|---|
| Drivers | Vendor/community libraries used by thousands of boards (Adafruit BNO08x, Pololu VL53L1X, Teensy SD/SDIO, Wire, Serial) | Written from scratch: SHTP for the BNO085, SDIO, UART, PWM |
| Scheduler | FreeRTOS: decades of field use | Hand-written PendSV context switcher |
| Tested on hardware | Libraries yes, our glue no | Nothing |
| What can go wrong | Our code | Our code, our drivers, our register setup, our scheduler |

The risk for V0 isn't the language, it's the amount of unproven code between the sensor
and the log file. Every layer written from scratch is another thing to debug on the bench
with a scope before the April deadline. AI agents write that code fast, but they can't
check it against the silicon. Only bench time does that, and bench time is the bottleneck.

What the old Rust branch had going for it (memory safety, a good type system) is real,
but it doesn't help with "is register X set right" or "does the BNO085 answer after a
reset", which is where bring-up time actually goes.

## Why keep Rust at all

- The control logic (state machine, estimator, mixer, params, console, MAVLink) is
  hardware-free and was easy to make solid in Rust; it's tested on the PC the same way
  as the C++ version.
- If the Rust hardware layer passes the same bench reports as C++, it becomes a real
  option for V1.
- **RTIC instead of our own RTOS:** RTIC is small, widely used on Cortex-M, and checks at
  compile time that tasks share data safely. Writing a scheduler ourselves added risk and
  no features we need.

## How to compare them

Both versions have the same parameter names, log format, console and bench plans. Run
`python tools/bench.py run <device>` in each folder and compare the reports. Same
hardware and same checks, so the numbers can be compared directly.

## When to revisit

After V0 flies on C++. If the Rust version passes every bench plan and a `system` run,
moving V1 to Rust is a reasonable choice. Until then it's the experiment, not the plan.
