# Agent log

Agents (Codex, Gemini) append here as they work; see AGENTS.md. Newest session at the bottom.

## Status

- Branch `rust/v1` at 85e69b5 (parts + tests restructure). 105 PC tests passed on Linux;
  nothing has run on the Teensy yet.
- Next: plan step 0 (setup check) in AGENTS.md.

## Needs Advait

- (nothing yet)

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
