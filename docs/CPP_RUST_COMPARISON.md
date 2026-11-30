# C++ / Rust hardware comparison and offline plan

Hardware tests are paused by Advait. Do not upload until resumed. Working Rust branch: agent/bringup; C++ reference: codex/cpp-hardware-comparison (1c24a51).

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
