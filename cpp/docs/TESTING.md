# Testing the C++ version on a PC

This page answers: what the C++ host tests cover, what they do not, how to run them, and how many there are.

Checked against the code on 2026-12-05.

## Count

On 2026-12-05, `python tools/host_tests.py` built and ran 35 tests on Linux: 35 passed, 0 failed. The test binary ran in about 0.01 s. The count is the number of `TEST(` macros in `test/`:

```
grep -c '^TEST(' test/test_drivers.cpp test/test_logic.cpp
```

| File | Tests |
|---|---|
| `test/test_drivers.cpp` | 18 |
| `test/test_logic.cpp` | 17 |
| Total | 35 |

From: [test_drivers.cpp](../test/test_drivers.cpp), [test_logic.cpp](../test/test_logic.cpp)

## Running

| Task | Command, from `cpp/` |
|---|---|
| Build and run all tests | `python tools/host_tests.py` |
| Run again without rebuilding | `.cache/host_tests` (`.cache\host_tests.exe` on Windows) |
| See one test's result | `.cache/host_tests \| grep <test name>` |
| Build the simulated bench | `python tools/host_tests.py --sim` |
| Choose the compiler | set `CXX`. Otherwise the script uses `g++`, then `clang++`. |
| Choose the MAVLink headers | set `MAVLINK_DIR` |

From: [host_tests.py](../tools/host_tests.py), [test_main.cpp](../test/test_main.cpp)

There is no option to run a single test. The binary always runs every test in registration order and prints `PASS <name>` or `FAIL <name>` for each, then `<n> tests, <m> failed`. A failed check prints the file, line and expression. The exit code is 0 only if every test passed.

## Build

| Item | Value |
|---|---|
| Flags | `-std=gnu++17 -O1 -g -Wall -Wextra -Wno-unused-parameter` |
| Sanitizers | `-fsanitize=address,undefined` on Linux only. Other systems build without sanitizers. |
| Sources | the files listed in `SOURCES` in `host_tests.py`: the core, the MS5611, MS4525DO, GPS, radio and servo drivers, the state machine, estimator, controller, mixer, flight core, console and telemetry, plus the three test files |
| Output | `.cache/host_tests` |
| MAVLink headers | first a copy under `.pio/libdeps`, then `MAVLINK_DIR`, else a `git clone` of `c_library_v2` into `.cache/` at commit `8d2386585671d65541b5b703a63d430176d4a15c`. The clone needs network access. |
| CI | job `cpp-host-tests` runs `python tools/host_tests.py` |

From: [host_tests.py](../tools/host_tests.py), [ci.yml](../../.github/workflows/ci.yml)

## Harness

The harness is in `test_framework.h`. It has three macros.

| Macro | Use |
|---|---|
| `TEST(name)` | defines and registers a test |
| `CHECK(cond)` | fails the test if `cond` is false |
| `CHECK_NEAR(a, b, tol)` | fails the test if a and b differ by more than tol |

From: [test_framework.h](../test/test_framework.h)

## Fakes

| Fake | Stands in for | What it gives the test |
|---|---|---|
| `fake::I2c` | `I2cBus` | a handler function that answers each transaction, and a transaction count |
| `fake::Uart` | `ByteStream` | an RX queue the test fills with `feed()`, a TX byte vector, the current baud, a count of `begin` calls, and a settable free space |
| `fake::Log` | `LogOutput` | all written text, and `contains()` |

From: [fakes.h](../test/fakes.h)

## Test groups

| Group | Tests | What they check |
|---|---|---|
| MS5611 | `ms5611_crc_matches_an520_example`, `ms5611_compensation_matches_datasheet_example`, `ms5611_cold_uses_second_order_correction`, `ms5611_driver_produces_samples_and_recovers`, `ms5611_rejects_bad_prom_crc` | CRC-4, the compensation formula against the datasheet example, the cold correction, the driver against a simulated chip including recovery, and a bad PROM giving a fault |
| MS4525DO | `ms4525_decode_type_a`, `ms4525_airspeed_formula`, `ms4525_zeroes_offset_at_startup` | decoding, airspeed from pressure, startup zeroing |
| NMEA | `nmea_parses_gga_and_rmc`, `nmea_rejects_bad_checksum_and_handles_south_west`, `nmea_builds_pmtk_commands` | the parser and the PMTK command builder |
| GPS driver | `gps_driver_publishes_one_sample_per_epoch_and_switches_baud`, `gps_without_satellites_still_publishes`, `gps_driver_falls_back_to_default_baud_when_silent`, `gps_restart_preserves_module_baud` | one sample per epoch, baud switching and fallback, restart |
| Radio | `radio_decodes_rc_override_and_rejects_ignore_values`, `radio_send_drops_instead_of_blocking` | RC decoding and the full-buffer drop |
| Servo | `servo_duty_math` | pulse width to duty cycle |
| Core | `periodic_skips_missed_periods`, `time_is_wrap_safe`, `log_line_format`, `params_set_get_range_and_file_lines` | timers, time wrap, log lines, the parameter registry |
| State machine | `state_machine_normal_sequence`, `state_machine_guards_refuse_unsafe_requests`, `state_machine_custom_table`, `event_detector_requires_arm_switch_toggle` | the rule table, guards, a custom table, the arm switch |
| Algorithms | `pid_p_i_d_and_limits`, `quaternion_to_euler_known_rotations`, `estimator_applies_mounting_rotation`, `mixer_functions_reverse_and_disarmed` | PID terms and limits, Euler conversion, mount rotation, mixer functions |
| Pipeline | `flight_core_arms_flies_and_failsafes`, `flight_core_refuses_arm_without_required_sensors` | the whole control step from inputs to pulses |
| Services | `console_set_records_the_change_in_the_log`, `telemetry_param_set_over_mavlink`, `health_report_rate` | console `set`, MAVLink `PARAM_SET`, the health line rate |

From: [test_drivers.cpp](../test/test_drivers.cpp), [test_logic.cpp](../test/test_logic.cpp)

## Not covered on the PC

| Part | Why |
|---|---|
| BNO085 driver | uses the Adafruit library, Arduino only; not in `SOURCES` |
| VL53L1X driver | uses the Pololu library, Arduino only; not in `SOURCES` |
| SD logger | uses the Arduino SD library; not in `SOURCES` |
| FreeRTOS tasks, mailboxes and buffers in `flight_main.cpp` | not in `SOURCES` |
| Servo hardware output | the `analogWrite` code is inside `#ifdef ARDUINO`; only the duty math is tested |

From: [host_tests.py](../tools/host_tests.py), [servo_outputs.cpp](../src/drivers/servo/servo_outputs.cpp)

These parts are checked on the board with the bench tools. See [BENCH_TESTING.md](BENCH_TESTING.md).

## Simulated bench

`python tools/host_tests.py --sim` builds `.cache/sim_bench_baro`. It runs the real console, the real MS5611 driver and the health reporter against a simulated MS5611 whose noise gets smaller as the oversampling ratio grows. It opens a pseudo-terminal and prints its path. Then `tools/bench.py` can run the baro bench plan against it without hardware:

```
.cache/sim_bench_baro &
python tools/bench.py run baro --no-upload --auto --port /dev/pts/N
```

It links with `-lutil` and includes `<pty.h>`. It was built on Linux on 2026-12-05. The source comment also names macOS; that was not checked.

From: [sim_bench_baro.cpp](../test/sim_bench_baro.cpp), [host_tests.py](../tools/host_tests.py)
