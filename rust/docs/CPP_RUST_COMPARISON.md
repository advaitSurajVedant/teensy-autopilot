# C++ / Rust hardware comparison and offline plan

> Working notes from 2026-11-30, kept for the reasoning. Both problems described here (the IMU and the
> rangefinder failing in Rust) are fixed, and everything has run together since. Current state:
> [HANDOFF.md](../../docs/HANDOFF.md).

Advait resumed hardware testing on 2026-11-30. Working Rust branch: agent/bringup; C++ reference: codex/cpp-hardware-comparison (1c24a51).

## Evidence and what it establishes

| Device | Rust | C++ on unchanged wiring | Interpretation |
|---|---|---|---|
| BNO085 | Arbitration errors, no sustained stream | 13/13 stationary bench; 50/100/200 Hz sweep passes | Rust transport/configuration needs investigation; hardware supports streaming |
| VL53L1X | No ACK after reset | Valid distances near 1.3 m, but slower than requested and invalid returns too | Not simply a disconnected device; no calibrated accuracy claim |
| GPS | 5 Hz and baud/rate sweep PASS | Not yet retested on C++ | Retain Rust GPS fixes |
| Barometer | Bench/configuration sweep PASS | Not yet retested on C++ | Use as bus regression control |

Evidence: bench_results/imu/20261130-115217, imu/20261130-115256-config, range/20261130-115456; Rust reports indexed by docs/SENSOR_CONFIGURATIONS.md. C++ range's target phase was skipped, so the overall bench remains FAIL. Its interrupted sweep is partial evidence only.

## Ordered offline work

1. **IMU mode lifecycle:** both implementations enable a new rotation report without disabling the old one. Reproduce in Rust with captured fake commands, disable the inactive report, preserve the report type while decoding and discard queued old-mode reports. Test round-trip mode changes and gyro-only silence.
2. **I2C parity candidate:** compare installed Teensy WireIMXRT.cpp with imxrt-hal 0.6.1 and teensy4-bsp 0.6.0. Wire uses oscillator 24 MHz, filters, longer bus-idle detection and explicit pad drive/pulls; BSP defaults to 8 MHz ideal timing and inherited pad settings. Match Wire's known-working settings in the platform layer, without changing control clocks or external dependencies. Build-only is not proof of sensor recovery.
3. **Range lifecycle:** compare Pololu init (reset release then 5 ms boot delay, model ID check, bounded waits) with ULD split calibration. Add realistic reset/boot-delay fakes and fix any demonstrated scheduling issue. Keep 500 ms calibration deadline. Do not replace the driver or tune periods blindly: the C++ rate discrepancy still needs measured investigation.
4. **Offline validation:** run the full PC suite, upload-helper tests, and build all Rust environments. Commit small verified steps; log hardware candidates as unverified.

## Next board session (only after user resumes)

- Upload selftest with automatic retries and verify hello; check barometer first as a bus control.
- Run IMU/range separately; record address ACK, model ID/boot stage, controller status and complete configuration. Do not infer wiring failure merely from an initialization failure.
- Rerun IMU rate/mode sweep and range configuration sweep; verify restored defaults. Use known target for range accuracy and physical rotation for IMU axes.
- If parity restores streaming, compare one timing difference at a time to establish cause. If not, inspect SHTP chunk/repeated-header handling and repeated-start/STOP behavior against the C++ implementation.
- Run integrated flight, verify 100 Hz and unchanged unarmed throttle 1000 us / surfaces 1500 us. Missing radio/airspeed must still prevent arming.

Range rate reference: ST UM2510 explains that an intermeasurement period below the actual timing budget can double the observed period. This is a hypothesis for the C++ rate result, not an established diagnosis: https://www.st.com/resource/en/user_manual/um2510-a-guide-to-using-the-vl53l1x-ultra-lite-driver-stmicroelectronics.pdf

## Offline changes completed

- `5c3efd6`: four fake regressions demonstrated IMU lifecycle bugs and early range probing; all 115 host tests pass after fixes. Existing range timeout and unavailable-device behavior remains checked.
- I2C parity candidate uses the same 24 MHz oscillator root as Wire. At 400 kHz: CLKHI/CLKLO 26/28, SETHOLD/DATAVD 18/12, filters 2/2, BUSIDLE 3600; at 100 kHz: 55/59, 40/25, filters 5/5, prescale 2, BUSIDLE 3000. Pin-low timeout is ~15 ms. Pads use open drain, SION, hysteresis, 22 kOhm pull-up, drive R0/4, medium speed, fast slew, matching Wire. HAL polling FIFO watermarks remain unchanged because its single-byte receive path differs from Wire.
- The clock-root change is limited to LPI2C. Never call the BSP's `board::lpi2c` helper afterward: it assumes 8 MHz. Recovery preserves the timing registers. Added a selftest readback check to verify active timing after the next upload.
- These electrical settings are a controlled comparison candidate, not a proven root-cause fix. No hardware was accessed after the pause request.
- Range boot readiness now tests bit 0 as Pololu does, rather than the ULD dependency's whole-byte equality. Fake status 3 failed before and passes after; current suite is 116 tests. Board diagnostics include the raw boot register. Earlier raw logs had a NACK immediately after each reset, followed by no further logged I2C errors during boot polling; this makes boot-delay/status handling worth testing, but does not establish the actual successful-read byte on that run.

## Resumed hardware result

Rust checkpoint 9775577 now passes IMU and range hardware selftests, all 90 logic cases, five platform checks, barometer and GPS. Combined fixes restore sensor operation; individual timing/boot contributions have not yet been isolated. Evidence: selftest/20261130-124847 through 124900. Sustained configuration sweeps follow.

### Warm-upload recovery fix (4a13972)

IMU sweep passed at 50/100/200 Hz and both rotation modes (imu/20261130-125003-config). Range selftest passed but its isolated bench after an IMU upload got stuck BUS_BUSY. Wire's force_clock() revealed a missing recovery mechanism: resetting the controller does not finish a slave transfer interrupted by upload. Added bounded open-drain clocks and STOP, preserving pin mux/direction afterward. Fake tests cover a nine-clock release and a permanently held SCL. Range then passed 42/42 sweep checks without a power cycle (range/20261130-125415-config), including 50/20/10/5 Hz and restored defaults. Distance accuracy remains unverified without a known target.
