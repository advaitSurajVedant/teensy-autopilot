# Agent log

Agents (Codex, Gemini) append here as they work; see AGENTS.md. Newest session at the bottom.

## Status

- Branch `agent/bringup`; checkpoint 84b6c45 includes the supplied staged restructure.
- All ten firmware environments built successfully; initial 105 PC tests passed.
- Upload retries committed (3d179d8); isolated simulation clocks (4a47447), 106 PC tests pass.
- Startup and USB data-endpoint faults fixed and confirmed: two successive
  selftest uploads each took 2 attempts and each answered #hello on COM4.
- Next: on-board logic tests, clock/PWM tests, then sensor bring-up.

## Needs Advait

- Nothing currently: Advait pressed the button to recover the old startup-panic
  firmware. Subsequent USB reboot/uploads now work without a button press.

## Sessions

## 2026-11-29 23:38 EST - Codex

- Read AGENTS.md and the four project documents. Started step 0.
- Actual starting HEAD is rust/v1 at 39d65b2, not 85e69b5 as the old Status said. The parts restructure is already staged (many files); preserving that existing work and unrelated untracked files.
- Created agent/bringup from rust/v1, carrying the existing working tree without rewriting history.
- Rust 1.97.0 ARM64 host and thumbv7em target installed; PlatformIO 6.2.0 available. Default python is MSYS Python without pyserial; checking the existing project venv.

- Step 0 PASS: all 105 PC tests on Windows ARM64 after normalizing diagnostic path separators in Fail::Display. Existing tests caught two failures from Windows backslashes; no tests weakened. Output: bench_results/setup/pc-setup.log.
- USB: no CDC serial port yet, but Windows sees VID_16C0/PID_0478 (Teensy bootloader), so upload can proceed.
- Fixed scripts/pio_cargo.py to register the checkprogsize alias required by the Teensy HEX builder. Flight now builds successfully.
- First checkpoint includes the already-staged parts restructure supplied at session start, plus the path-format and build-hook fixes, to establish a reproducible baseline on agent/bringup. Unrelated untracked files are left alone.
- Step 1 PASS: flight, selftest, and all eight bench environments. Build log:
  bench_results/setup/build-all.log (flight was verified separately).
- User priority: added three upload attempts with 3 s gaps and bounded loader waits,
  shared by tools/test.py, tools/bench.py, and direct pio uploads. Four mocked retry
  tests pass. Verification upload 1 succeeded on attempt 2 (first failed writing);
  no CDC serial port appeared within 20 s, so hello NOT confirmed. Evidence:
  bench_results/setup/upload-verify-1.log. Second upload underway.
- Corrected AGENTS.md rule 5 per Advait: disarmed surfaces at 1500 us are correct,
  throttle/motor must stay <=1000 us. No output-default or arming changes were made.
- PC rerun: 104/105, fake airspeed test got 19 rather than 20 samples. SimBoard
  currently resets a single global clock across parallel tests; investigating that race.
- Priority verification upload 2 FAILED after 3/3 timed-out loader attempts;
  no hello. Evidence: bench_results/setup/upload-verify-2.log. Both requested
  verification cycles were attempted, but the two successful hello checks remain blocked.
- Found deterministic startup panic: RTIC calls BSP Peripherals::steal(), which
  calls board::instances(); our board::init_with called board::instances() again.
  BSP asserts on the second call, before USB initialization. Passed cx.device
  through board::init/init_with in flight, bench and selftest. Fixed selftest builds
  (bench_results/setup/build-startup-fix.log). Cannot fake this ownership assertion;
  hardware boot confirmation still required.
- Added a nested SimBoard regression: FAILED before fix (5000 us instead of 50 us),
  demonstrating shared-clock interference without relying on thread scheduling.
- 4a47447 fixes simulation-clock interference with one Cell-backed clock per run;
  all 106 PC tests PASS. 3d179d8 adds retrying uploads plus corrected safety rule.
- Button-assisted recovery: uploader waited without timeout per Advait, failed
  writing on attempt 1, succeeded on attempt 2. COM4 appeared but serial writes timed out.
  A no-button upload also succeeded on attempt 2, proving USB reboot worked, but no hello.
- Found second hardware bug: imxrt-usbd requires bus.configure() after USB reaches
  Configured. Missing call left bulk endpoints disabled although enumeration/control
  transfers worked. Added the transition (and reconfiguration after USB reset).
- Requested verification now PASS twice: uploads with both fixes each succeeded
  on attempt 2; both answered #hello,selftest,rust,4a47447-dirty on COM4.
  Neither needed another button press. Evidence in bench_results/setup/:
  upload-usb-fix-1.log, hello-usb-fix-1.log, upload-usb-fix-2.log, hello-usb-fix-2.log.
  The second open initially hit Windows' stale COM listing, then succeeded; Link
  now retries opening for up to 20 s after enumeration.
- All ten environments also built with the RTIC ownership fix:
  bench_results/setup/build-startup-all.log. USB endpoint fix verified in selftest;
  remaining environments will be rebuilt before their hardware runs.
