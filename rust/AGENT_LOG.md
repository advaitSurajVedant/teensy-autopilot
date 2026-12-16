# Agent log

Agents (Codex, Gemini) append here as they work; see AGENTS.md. Newest session at the bottom.

## Status

- Working on `agent/bringup`; hardware resumed by Advait. 130 current PC tests PASS; latest radio/airspeed changes are host-tested, board rerun pending (no serial port). Current hardware: 93 logic cases, all five platform checks, IMU/range/barometer/GPS selftests PASS.
- Two requested selftest uploads each took 2 attempts and answered #hello on COM4.
  Every upload path retries automatically (3 total attempts).
- Fixed startup/USB, clock/PWM timing, I2C recovery/scanning, BNO085 oversized
  packets, range calibration hangs, and SD startup/console starvation.
- Flight runs at 100 Hz, stayed unarmed/preflight for a minute, throttle 1000 us,
  surfaces 1500 us. Integrated bench still FAIL due to missing/unhealthy sensors.
- C++ comparison now proves both IMU and range can stream on this wiring. Rust fixes restore sustained IMU/range streams; see the comparison plan. GPS works on pins 7/8
  after swapping its signals; all ten builds pass with updated IRQ maps and docs.

## Needs Advait

- XR1 loopback PASS after normal power-cycle. Teensy remains on isolated loopback firmware; A is RX-as-TX, B is RX (ELRS 3.6.4). Restore an appropriate receiver protocol and autopilot firmware before resuming autopilot tests. Telemetry RSSI decoding/reporting needs investigation: raw display -250/-251 dBm is implausible.

- New XR1/airspeed setup: identify exact airspeed carrier/part and SDA/SCL versus TX/RX labels; MS4525DO itself is I2C/SPI. Identify whether the second radio is the Pocket transmitter or a separate TX-capable module (two XR1 receivers are not a supported RF pair). Bind/configure ELRS MAVLink mode per docs/RADIO_AIRSPEED_BRINGUP.md.
- Latest connection checks found no serial ports. Reconnect Teensy for new board tests; no new RX or airspeed hardware success claimed.

- GPS sends valid NMEA indoors but reports no fix / zero satellites. A sky-view test is needed for satellite acquisition and position accuracy; no UART rewiring is indicated by the passing communication/configuration tests.
- Range transport/configuration now passes, but distance shifts markedly across timing budgets (roughly 5..120 mm on the stationary setup). Need a known-distance flat target and unobstructed sensing face to distinguish near-field/optical conditions from remaining driver calibration differences. Requested a ~30 cm target asynchronously; continuing other checks. IMU motion/axis accuracy also still needs physical movement.
- Remaining shared-bus issue: intermittent barometer NACKs (~7/min in latest strict flight run). Timing and STOP-sequence fixes do not eliminate them. Next diagnostic: compare 100 kHz vs 400 kHz and capture SDA/SCL with a logic analyzer if available; do not assume wiring is at fault.
- No SD card in Teensy; actual card read/write remains pending. Airspeed and radio remain absent.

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
- d1762de fixes RTIC peripheral ownership, USB bulk endpoint setup, and Windows COM-open race. Step 2 PASS: 80/80 logic cases on Teensy, report bench_results/selftest/20261129-235108/. app/hundred_cycles: 0.03 ms (see report.json for exact microseconds). Running clock and PWM next using the already-uploaded selftest.
- Step 3 initially FAIL: GPT time was 24x slow (DWT measured 239995 us while GPT reported 10000); PWM appeared 42 us. BSP PERCLK is already 1 MHz. Fixed GPT divider to derive from PERCLK_FREQUENCY. All 3 clock tests now PASS: bench_results/selftest/20261129-235208/.
- Reran all 80 logic tests with corrected clock: PASS, bench_results/selftest/20261129-235218/. app/hundred_cycles is 600 us (the earlier 25 us was invalid due to the clock bug).
- PWM still FAIL after clock correction: 1017 us vs 1000 +/-10, repeated in bench_results/selftest/20261129-235217/ and 20261129-235250/. Relative PIT reload adds register/handler time every edge; switched to absolute edge deadlines and removed a duplicate LDVAL subtraction (HAL already subtracts one). Hardware rerun underway.
- Windows CP1252 stdout crashed when printing the failed approximately-equal assertion before reports could be saved. test.py and bench.py now escape unrepresentable console characters; report content remains UTF-8.
- PWM PASS with unchanged 10 us width / 50 us period tolerances: bench_results/selftest/20261129-235423/. Proceeding to step 4.
- 3464d60 commits the clock/PWM fixes and console encoding protection.
- I2C FAIL: nothing answered, bench_results/selftest/20261129-235440/.
  MS5611 FAIL: no samples, bench_results/selftest/20261129-235441/.
  Diagnostic rerun bench_results/selftest/20261129-235544/ reports status
  33554433 (0x02000001: BUS_BUSY plus transmit-ready), before any address
  transfer. Need to check pad levels/pull-ups and controller recovery next;
  do not yet blame individual sensors. Selftest diagnostic additions are uncommitted.
- 2026-11-30: tool session resumed with no Teensy enumerated; Advait confirmed
  it is unplugged. Further hardware steps blocked on reconnection.

## 2026-11-30 10:54 EST - Codex (continued after reconnect)

- Reconnected COM4; preceding upload exhausted its retries while unplugged.
  New upload succeeded on attempt 2. Scan found only 0x4A:
  bench_results/selftest/20261130-105453/. Baro/IMU/range/GPS selftests then failed:
  20261130-105511, 105512, 105540, 105542 under bench_results/selftest/.
- Baro bench PASS 17/17: bench_results/baro/20261130-105606/. Pressure ~98.5 kPa,
  default ~69-70 Hz and OSR256 ~208 Hz, no device errors. This proves baro wiring
  works and makes the preceding scan/recovery behavior suspect.
- Fresh selftest MS5611 PASS: bench_results/selftest/20261130-105754/.
- Added scan regression requiring address-only probes (no payload consumption),
  confirmed FAIL before fix. Switched both scan paths from byte reads to empty
  writes; all 107 PC tests PASS (bench_results/setup/pc-scan.log).
- Hardware empty-write scan revealed alternating phantom ACKs after NACKs
  (bench_results/selftest/20261130-105756/); MS5611 afterward still PASS (105757).
  Investigating LPI2C recovery: flush/disable was not a full controller reset.
  Added reset with timing-register preservation and a bounded bus-idle wait;
  hardware validation pending. Temporary GPIO PSR diagnostic was inconclusive
  and removed; selftest now records the first five raw controller error statuses.
- I2C recovery validation PASS for connected devices: scan now finds [0x4A,0x77], missing only unwired airspeed (expected FAIL unchanged), bench_results/selftest/20261130-105946/. IMU still produces no reports (105947); debugging its protocol next. All 107 PC tests PASS before checkpoint.

## 2026-11-30 11:15 EST - Codex

- Advait reconnected the Teensy; resumed hardware work. I2C scan/recovery fix is
  committed as 1c1ff9b. Barometer remains verified; IMU investigation follows.
- Found BNO085 boot advertisement is 276 bytes, larger than the old 252-byte read.
  Added a regression (failed before fix), drain oversized packets in 28-byte payload
  chunks with repeated SHTP headers removed, and test normal multi-chunk assembly.
- Hardware at 400 kHz still fails with ARBITRATION_LOST (0x801), including
  bench_results/selftest/20261130-110839/. At 100 kHz startup drains correctly but
  only 12 samples arrive before arbitration errors (20261130-110917).
- Explicit Wire-style pad settings + 125 ns glitch filter did not fix it:
  20261130-111245 (400 kHz, no samples), 20261130-111322 (100 kHz, 5 samples).
  Removed those experimental settings and temporary packet trace; retained default
  400 kHz. No hardware assertions weakened.
- Adafruit explicitly lists BNO085 I2C timing/clock-stretch incompatibility with
  i.MX RT10xx: https://learn.adafruit.com/i2c-addresses/troublesome-chips . This is
  consistent with the observed arbitration errors, not proof of a wiring defect.
- Fixed IMU bench unattended mode: initial still phase was skipped because it
  followed an operator prompt. Moved the initial placement instruction to setup;
  optional rotation still needs an operator. Rerunning full automatic bench.

- IMU automatic bench still FAIL (3/13), bench_results/imu/20261130-111414/.
  All 109 PC tests PASS; packet regression also passed on the board. Moving to range/GPS.
- 68c0498 commits BNO085 chunked reads and the IMU automatic-bench phase fix.
- Range selftest still NACKs 0x29 (status 0x03000400):
  bench_results/selftest/20261130-111505/. Pin 32 maps to GPIO2 B0_12 as expected;
  XSHUT reset/release and 100 ms boot deadline reviewed. Range bench FAIL 3/8:
  bench_results/range/20261130-111535/. Target phase skipped (operator needed);
  slow phase still recorded no samples. Physical target verification remains pending.
- GPS selftest FAIL: bench_results/selftest/20261130-111520/. GPS bench FAIL 6/11:
  bench_results/gps/20261130-111614/, zero received bytes across both phases.
  Checked LPUART6, pin 0 RX/pin 1 TX, 9600 baud, RX interrupt bindings and HAL
  configuration. Need physical signal/power checks before blaming parser/rate logic.
- Reproduced ULD calibration busy-wait with a fake that eventually becomes ready:
  regression FAIL before fix (bench_results/setup/pc-range-before.log). Split init
  into register setup and polled calibration with 500 ms timeout; all 110 PC tests
  PASS (pc-range-after.log). Board calibration regression PASS; real device still
  does not acknowledge. No test limits changed.

- Advait confirmed GPS is powered at 3.3 V with GPS RX on pin 7 and TX on 8: this
  differs from expected TX -> 0 / RX -> 1 and explains absent GPS input. Told him
  the expected wiring. Range XSHUT32, VIN3.3V/GND and shared IMU I2C bus match
  the intended wiring; still need continuity/voltage/address checks for range.
- 6f2b590 commits bounded range calibration. Latest board run:
  bench_results/selftest/20261130-111741/ (4 logic PASS; missing range FAIL).
- All 84 updated board logic cases PASS: bench_results/selftest/20261130-111827/;
  app/hundred_cycles 590 us. All ten firmware environments rebuilt successfully:
  bench_results/setup/build-final-all.log.
- Flight first appeared to fail boot: no USB within the host discovery timeout
  (bench_results/setup/bench-system.log). It eventually enumerated; SD acquisition
  retries were taking tens of seconds and its equal-priority task starved console.
  Initial system report had no parsed data: bench_results/system/20261130-112001/.
- Bounded SD acquisition to 2 s with a real-clock SPI deadline, and raised console
  priority above SD. Upload succeeded on attempt 2, USB now answers promptly.
  System report bench_results/system/20261130-112110/: 10/17, failures from IMU,
  unwired airspeed and remaining preflight; baro ~90 Hz, 0 errors; estimator 20 Hz.
- One-minute flight validation: bench_results/system/20261130-flight-minute/.
  5999 control records over 59.98 s (100 Hz), max computation 8 us, missed counter
  unchanged at 1 throughout. Armed always 0, throttle always 1000 us, surface1
  always 1500 us. Console arm request explicitly refused (console arming disabled);
  no arming settings changed. Initial defaults restored after rate measurement.
- User now requests GPS on pins 7/8 because wires cannot reach 0/1. Implementing
  this next, with TX/RX crossing explained; future radio will move to Serial1.

- Implemented requested GPS remap: LPUART4 / Serial2 pins 7 RX, 8 TX, including
  IRQ bindings in flight, selftest and bench. Future radio moved to LPUART6 /
  Serial1 pins 0 RX, 1 TX. Updated wiring, test diagnostics and AGENTS.md.
- GPS remap selftest uploaded on attempt 2 and answered #hello on COM4;
  report bench_results/selftest/20261130-112517/: four logic PASS, real GPS FAIL
  (no NMEA yet; signal-wire reversal still needs correcting). Board currently
  runs this selftest firmware. No radio is connected.
- Final host validation: all 110 PC tests PASS (bench_results/setup/pc-remap-final.log),
  all four upload-retry regression tests PASS (upload-retries-final.log); Python
  tool syntax and git diff whitespace checks PASS. All three firmware IRQ maps
  match the new UART owners. No stale GPS/Serial1 wiring remains in active docs.
- All plan steps have been attempted; successful portions and hardware blockers
  are recorded above. Further meaningful sensor verification needs the physical
  wiring actions under Needs Advait. No failed hardware assertions were weakened.

- GPS remap: all ten environments PASS, bench_results/setup/build-gps-remap-all.log.
  Advait supplied a wiring photo; IMU and GPS power LEDs are lit. Range wiring is
  partially obscured beneath GPS; photo alone cannot verify end-to-end continuity.

## 2026-11-30 11:28 EST - Codex

- Advait swapped GPS signals: TX -> Teensy 7, RX -> Teensy 8. GPS remap committed
  as 073e8da. Reran the existing selftest without upload: all 5 PASS, including
  real NMEA reception in 164.12 ms. Report: bench_results/selftest/20261130-112802/.
- GPS bench upload succeeded on attempt 2 and identified bench_gps over COM4.
  Recording both default 5 Hz and configured 1 Hz phases next.
- GPS full bench PASS 11/11: bench_results/gps/20261130-112819/. Measured 5 Hz
  default and 1 Hz after command, no gaps, zero checksum errors during the default
  phase (140 valid sentences, 6159 bytes). No position fix indoors, as expected;
  satellite acquisition is not established by this bench. Checking flight integration.
- Flight integration GPS PASS: bench_results/system/20261130-112924/ shows 5 Hz,
  health ok and zero driver errors; system still fails on IMU/unwired airspeed.
- Found imxrt-hal 0.6.1 Status::from_registers does not mask FIFO before shifting;
  TXEMPT aliases STAT OR and falsely increments UART overrun counts per byte.
  Read actual STAT for that counter, and avoid reading DATA when RX is empty.
  Hardware before: 11962 overruns for 11921 bytes. After: counter remains 2 from
  startup across 486..11926 received bytes, zero additional UART errors, GPS 5 Hz.
  Evidence: bench_results/system/20261130-113133/. External dependency unchanged.
- Added GPS baud restart regression; FAIL before fix (9600 vs expected 57600).
  begin() now retains the current baud when restarting, so a change back to 9600
  is sent at the speed the module still uses. All 111 PC tests PASS and all 6 GPS
  board tests PASS: bench_results/selftest/20261130-113303/.
- User requests wider configuration testing, supported/verified ranges documented,
  and individual visual reports. Preparing reproducible configuration sweeps and
  reports that distinguish passing devices from unresolved IMU/range failures.

## 2026-11-30 11:43 EST - Codex

- Added tools/config_sweep.py for reproducible frequency/configuration sweeps with
  recorded restoration to defaults; tools/quick_reports.py creates individual
  PNG/HTML cards from raw report/CSV evidence. Added docs/SENSOR_CONFIGURATIONS.md
  with exact discrete values, default settings, commands and verification limits.
- GPS sweep PASS 70/70: bench_results/gps/20261130-113456-config/. Tested 1/2/5/10 Hz;
  9600/19200/38400/57600/115200 baud; returned to 9600/5 Hz successfully. No fix indoors.
- Barometer sweep PASS 64/64: bench_results/baro/20261130-113750-config/. All five
  OSRs (4096,2048,1024,512,256) yielded ~69,104,139,208,208 Hz. Temperature cadences
  1/10/100 yielded ~42/76/83 Hz. Defaults restored. Absolute calibration not tested.
- Range sweep still FAIL: bench_results/range/20261130-114032-config/; no samples
  across short/long modes and 20/50/100/200 ms budgets. No checks weakened.
- Added selftest #xshut diagnostics. First PSR read falsely appeared low because
  GPIO's input path was disabled; enabled SION on pin 32 for actual pad readback.
  bench_results/selftest/20261130-114226/ confirms requested low/high matches actual
  0/1 at Teensy pin 32; I2C still NACKs 0x29. Thus reset GPIO works at the MCU;
  continuity to sensor XSHUT and VIN/GND/SDA/SCL at the sensor remain to be checked.
- Corrected range.mode help text: ULD supports short/long; value 1 aliases long,
  it is not a third medium mode. Behavior unchanged, documentation now accurate.
- Installed matplotlib into the project venv to generate plots; previous venv
  lacked it. GPS/baro visual cards rendered and visually checked. IMU sweep running.

- Final IMU sweep FAIL 7/30: bench_results/imu/20261130-114332-config/; only four
  samples at 200 Hz, no sustained stream at any tested setting. Five individual
  PNG/HTML cards generated under bench_results/reports/20261130/ and visually checked.
- Improved PWM validation to sample the actual pin-2 pad (SION enabled), not only
  its output latch. Board test PASS with unchanged timing tolerances:
  bench_results/selftest/20261130-114530/. Clock PASS (114529), all 85 logic cases
  PASS (114510), app/hundred_cycles 600 us. All ten final firmware builds PASS:
  bench_results/setup/build-config-final-all.log. All 111 PC tests PASS.
- User now explicitly requests switching to C++ and its established libraries to
  compare hardware behavior. Checkpointing all Rust work and reports first, then
  creating a working branch based on cpp-freertos/v1. The original C++ branch will
  be preserved; this request supersedes the earlier Rust-only branch restriction.

## 2026-11-30 12:00 EST - Codex: offline Rust comparison

- User paused hardware work to unplug; all board commands stopped. Back on agent/bringup. C++ work saved as 661abf3 and 1c24a51 on codex/cpp-hardware-comparison; no original branch modified.
- C++ IMU full bench PASS 13/13 (imu/20261130-115217); sweep sustained 49.92/99.84/199.55 Hz, but mode switch doubled stream rate. Fixed in C++, build/35 host tests pass; board rerun pending.
- C++ range returns valid ~1.3 m measurements (range/20261130-115456), unlike Rust's no-ACK result. Overall bench FAIL: no 30 cm target phase, slow phase 5.42 Hz instead of 10. Range sweep interrupted by disconnect; cannot confirm restoration to defaults. Flight C++ build PASS; GPS/baro batch build interrupted.
- Offline priorities: reproduce/fix Rust mode switching; match the successful Wire clock/pad/timing setup as an explicitly unverified platform candidate; improve range reset/boot scheduling and diagnostics with fakes. Preserve safety defaults and all original hardware assertions.
- Four new fake regressions FAILED before the fix (111 old tests passed): inactive report not disabled, old-mode quaternion published, gyro-only traffic masking orientation loss, I2C probe before boot settling. All 115 PC tests PASS after fixes. Logs: bench_results/setup/rust-offline-before.log and rust-offline-fixed.log.
- Range now waits 5 ms after XSHUT release before the first probe, matching Pololu; this removes a demonstrated early-access defect but is NOT yet proven to explain the hardware no-ACK failure. Existing bounded calibration and missing-device tests remain intact.
- Additional Pololu comparison found boot readiness is bit 0 of FIRMWARE__SYSTEM_STATUS, while vl53l1x-uld 2.0.1 compares the full byte to 1. New fake regression FAILED for status 3, passed after masking bit 0; 116 PC tests PASS. Added raw boot-status diagnostics so a future failure does not automatically blame wiring. Evidence: bench_results/setup/rust-boot-mask-before.log and rust-offline-final-pc.log.
- Implemented I2C timing/pad parity with successful C++ Wire: 24 MHz root, explicit 100/400 kHz timing/filter/bus-idle values, ~15 ms clock-stretch timeout, explicit pull-up/hysteresis/drive. HAL FIFO polling remains unchanged. Candidate is BUILD-verified only, not hardware-proven. Added platform/i2c register readback selftest for the next session.
- All ten builds passed before final boot-mask change; rerunning after that change. Upload helper tests PASS 4/4. No safety defaults or arming rules changed.
- Final offline validation PASS: all 116 PC tests, 4 upload-helper tests, and all ten Rust environments after the boot-mask fix. Build evidence: bench_results/setup/rust-offline-build-final.log. New platform/i2c readback test compiles but has not run on hardware. Logic fixes checkpointed in 5c3efd6; final platform/boot-status checkpoint follows. Hardware remains paused; next actions are in docs/CPP_RUST_COMPARISON.md.

## 2026-11-30 - Codex: resumed hardware verification

- User reconnected Teensy and authorized continuing development. Testing Rust checkpoint 9775577, first selftest logic/platform then connected sensors.
- Selftest uploaded on attempt 2 and answered hello. All 90 logic cases PASS, app/hundred_cycles 600 us: selftest/20261130-124847. Platform 5/5 PASS including actual I2C timing readback, clock and PWM: 124854. Barometer 5/5: 124855; IMU 9/9: 124856; range 7/7: 124858; GPS 6/6: 124900. Offline fixes collectively restore Rust IMU/range operation on existing wiring; individual timing contributions are not isolated yet.
- IMU sustained bench PASS 13/13: imu/20261130-124935. Configuration sweep PASS 30/30: imu/20261130-125003-config, measured 49.91/99.85/199.70 Hz, game mode 99.86 Hz, defaults restored. No accumulated errors. Extended system report checks to include GPS/range and exact unarmed output values; existing absent-device assertions remain unchanged.
- Range warm-upload regression: selftest passed, but isolated bench and sweep failed after IMU operation (range/20261130-125129 and 125147-config). All attempts were failing with persistent bus-busy timing. Comparing Wire revealed force_clock() physically clocks a slave out of a partial transfer; Rust only reset the controller. Added bounded open-drain recovery (up to nine clocks, bounded SCL wait, STOP) with a fake test for partial transfer and permanently stuck SCL. PC suite now 117 PASS; bench_range builds. Hardware rerun underway.
- Physical bus recovery verified without a power cycle: range sweep PASS 42/42, range/20261130-125415-config; default restoration passed. Prior identical sweep failed with bus busy. Some distances are very short; no calibrated target available, so this verifies transport/configuration/rate only. Barometer/GPS regression benches and sweeps follow.
- Barometer bench PASS 17/17 (baro/20261130-125609); configuration sweep PASS 64/64 (baro/20261130-125636-config). Current hardware builds all pass including bus recovery. Range visual inspected: rate settings pass but distances change with budget; explicitly not an accuracy PASS.
- GPS bench PASS 11/11: gps/20261130-125836. Sweep PASS 70/70: gps/20261130-125912-config; 1/2/5/10 Hz and 9600/19200/38400/57600/115200 baud, defaults restored. No satellite fix indoors. Running final core tests, integrated system, and unarmed minute; missing airspeed remains an expected overall-system failure.
- Final core run: 91/91 on-board logic PASS (selftest/20261130-130141), platform 5/5 (130143), expected scan FAIL only missing airspeed (130144), IMU 9/9 (130145), range 7/7 (130147).
- System/20261130-130209: connected sensors healthy at IMU 99.84, baro 83.28, range 20.14, GPS 4.998 Hz; 25/29 checks, failures only airspeed and remaining preflight. Minute 130238-minute held 100 Hz, zero extra missed deadlines, all unarmed output values exact. However baro accumulated ~12 errors/min despite passing the existing 0.5/s tolerance; investigated rather than claiming clean operation.
- Fake conversion-latency regression FAILED (14 early ADC reads): Ms5611 timed conversion from before the blocking command write. Added a nonblocking wait-start phase on the next poll, so conversion time starts after transmission. Full PC rerun and a stricter zero-new-connected-sensor-errors flight minute are underway. GPS testing is complete and passed, but fix/satellites are zero indoors as explained to Advait.

## 2026-11-30 16:35 EST - Codex: GPS confirmation and integration follow-up

- Confirmed GPS testing complete: bench 11/11 (`gps/20261130-125836`), configuration sweep 70/70 (`gps/20261130-125912-config`), valid NMEA at 5.001 Hz with zero checksum errors; no position fix / zero satellites indoors. Documented limits and report link in docs/SENSOR_CONFIGURATIONS.md.
- Stricter integrated minute FAIL on barometer errors (`system/20261130-162838-minute`, `163018-minute`); GPS and other connected-device checks pass. First-eight diagnostic captures show controller NACK (0x03000400) on ADC and conversion commands. The conversion timing fix alone did not eliminate them.
- Added separate-transaction fake regression: failed before fix (`setup/baro-stop-before.log`); matching the TE reference driver with STOP between ADC/PROM selection and read now passes. All 119 PC tests PASS (`setup/baro-stop-after.log`). Flight built/uploaded on attempt 2 (`setup/baro-stop-upload.log`); strict shared-bus minute running.

- Latest strict minute `system/20261130-163527-minute`: FAIL only barometer error rate 0.1186/s; GPS/IMU/range zero new errors. Control exactly 100 Hz, no added missed deadlines, unarmed throughout, throttle 1000 us and all three surfaces 1500 us. STOP sequencing did not resolve shared-bus NACKs; retained as reference-driver parity, not a claimed hardware cure. Pausing further barometer diagnosis at this checkpoint; next investigation is bus-speed/electrical comparison.

- Final build verification: all ten environments PASS (`setup/baro-stop-build-all.log` plus flight upload log). All 93 board logic tests PASS (`selftest/20261130-163740`), app/hundred_cycles 610 us. Barometer 7/7 PASS (`163752`), GPS 6/6 PASS (`163754`), including real NMEA received in 240.91 ms. Restored flight firmware afterward (`setup/final-flight-upload.log`). Updated GPS bench wiring text to match actual 3.3 V / pins 7 and 8; old saved reports retain their original metadata.

## 2026-11-30 - Codex: XR1 / MS4525DO preparation

- Reviewed original C++ radio/airspeed drivers, PX4 MS4525DO driver, TE interfaces and official ExpressLRS MAVLink setup. XR1 requires explicit MAVLink mode for the existing Rust driver; MS4525DO is I2C/SPI unless the purchased carrier adds a UART bridge. Exact carrier and second radio identification requested asynchronously; no new hardware connection assumed.
- Preparing transport regression tests, bidirectional simulated radio checks and contributor extension guidance. Physical binding, RF settings and end-to-end telemetry cannot be inferred from UART TX counts.

- C++ reference review found the same permissive RC targeting and restart-state behavior; did not copy those defects. New failing regressions reproduced parser overflow at 267 bytes, stale RC after restart, and other-vehicle RC acceptance (`setup/xr1-before.log`). Fixed parser storage for signatures and reject unverified signed frames; reset receive state/freshness; filter target SysID; count short UART writes as drops. Flight restart also clears its shared RC sample.
- Airspeed regression reproduced wrong old offset after reversing pressure direction (`setup/airspeed-before.log`). Pressure-calibration changes now invalidate the old offset/sample; rate-only changes preserve calibration. Added type-B endpoints and status rejection coverage. Current PX4 trigger/read behavior documented as variant-dependent verification work, not blindly ported to unidentified hardware.
- Added simulated duplex heartbeat/RC and telemetry parameter-read round trips. Host serial tool `tools/radio_link_check.py` uses official pymavlink, only sends heartbeat/read requests, requires matching peer replies, opens with DTR low, writes JSON results. Three in-memory tests include one-way-only and wrong-peer failures; these are not RF tests. Project venv now has pymavlink 2.4.50.
- Full PC suite PASS 130/130 (`setup/xr1-final-pc.log`); Python tests PASS 7/7 including upload retries and round-trip checks. First four relevant builds PASS (`setup/xr1-airspeed-build.log`); final four builds also PASS after shared-RC invalidation and extra telemetry test (`setup/xr1-final-build.log`). Serial port enumeration twice returned none, so no upload or hardware/RF PASS claimed.
- Added interface/setup/test guide and contributor change map with a concrete incremental restructuring plan, linked from README. Radio bench now requires statistics and labels UART queuing separately from RF delivery. The existing sensor/control/state/logging boundaries are retained; larger mechanical splits are proposed with acceptance checks, not silently performed.

## 2026-12-01 - Codex: isolated two-XR1 loopback

- Advait explicitly authorized flashing XR1 A (Serial4 pins 16/17) as RX-as-TX and B (Serial1 pins 0/1) as RX, ELRS 3.6.4. Paused all other board work; autopilot source/firmware not modified for this task. Correction to earlier advice: RX-as-TX is supported by this configurator/version when deliberately flashed; two factory RXs alone are not the requested pairing.
- Read loopback README and flash_xr1s.py docstring. Fixed firmware download HTTP 403 with configurator User-Agent. Download and ZIP layout then succeeded. Fixed bridge compile error: addMemoryForRead requires HardwareSerialIMXRT, not HardwareSerial base pointer. Bridge builds/uploads on COM3; retries retained.
- Both A and B answered the CRSF bl command with UNIFIED_ESP32C3_LR1121_RX. Both subsequent esptool syncs failed; neither flash completed. Evidence: bench_results/setup/xr1-pair-flash.log. This does not match the "neither XR1 answers at all" missing-ground case.
- Per Claude hint, changed plain-UART baud to 115200 and separately retried A and B with --no-reboot-cmd. Both FAIL at Connecting (xr1-pair-tx-uart.log, xr1-pair-rx-uart.log). Read-only sync probes at 115200/420000/460800 returned zero bytes from both. The bl response confirms the application accepted the request, not that ROM entry/sync succeeded. ELRS 3.6.4 source uses an in-application SerialUpdate stub on ESP32; actual installed version's state is not established.
- Requested physical BIND-held power-on for both modules, leaving Teensy connected, then plain-UART retry. Awaiting that recovery; do not issue FLASHED or claim PASS. LQ/RSSI/telemetry LQ unavailable because no loopback run yet. Current Teensy firmware is the isolated USB/UART bridge. Autopilot board tests remain paused.

## 2026-12-01 - Codex: BIND recovery retry

- User confirmed BIND-held power-on, LEDs flashing sporadically. Retried both together with --no-reboot-cmd --watch 5 at 115200: both failed esptool synchronization (`setup/xr1-bind-recovery.log`). No firmware written, no RF test or LQ/RSSI available.
- Follow-up CRSF bl query returned UNIFIED_ESP32C3_LR1121_RX from both (`setup/xr1-after-bind-state.log`), proving both were running ELRS application command handling rather than a confirmed ROM bootloader. Subsequent 420000 sync returned no bytes. The button recovery did not establish a usable bootloader session.
- Next physical recovery: remove both bench power and Teensy USB to eliminate possible UART back-power, then hold XR1 BIND buttons while restoring XR1 supply; release buttons and reconnect Teensy USB. UART back-power is a hypothesis, not measured. No autopilot changes and all other board work remains paused.

## 2026-12-01 - Codex: confirmed ROM flashing retry

- User requested --no-reboot-cmd --watch 300 after another boot-mode entry. Started single exclusive board process; A now synchronizes with esptool, bootloader/partition hashes verify and main TX image is being written. Evidence: bench_results/setup/xr1-boot-retry.log. No other board work running.

- SUCCESS: A flashed as RX-as-TX full duplex and B as RX using plain UART at 115200; all written image hashes verified. Bridge and loopback uploads succeeded. Issued requested FLASHED power-cycle progress message; the requested --watch 300 is actively monitoring (same process, no concurrent serial owner). Initial output remains A/B zero bytes while awaiting normal XR1 reboot.

## 2026-12-01 - Codex: XR1 RF loopback PASS

- After user confirmed normal power-cycle, verified prior serial watcher had exited on USB unplug, then ran flash_xr1s.py --test-only --watch 300 exclusively. No XR1 reflashing. Teensy loopback upload succeeded; watcher exited early on PASS at 13 s.
- PASS: 10 consecutive clean seconds, 1268/1268 stick checks matched; receiver LQ 98%, telemetry LQ 96%. Final B receiver RSSI -18/0 dBm (second field is not an established second-antenna measurement), SNR 12. Final counts: A 3249 RC sent / 1791 bytes returned; B 48162 bytes / 1798 RC frames.
- No MISMATCH or bad-CRC problem lines. Startup briefly had zero RC/LQ before link acquisition. A telemetry RSSI displayed -250/-251 dBm: implausible, treat as a decoding/scaling/reporting issue pending investigation, not a valid RF measurement. LQ was 95..99% on B and 88..96% telemetry near the end, not a perfect-link claim.
- Evidence: bench_results/setup/xr1-loopback-after-cycle.log. Successful radio flash evidence: setup/xr1-boot-retry.log (watcher later disconnected during requested power-cycle). Both modules answered ROM synchronization and all flash hashes verified. The current loaded Teensy firmware is loopback, not autopilot. No other board work resumed.

## 2026-12-05 - Codex: SD logging bring-up

- User now has an SD card and requests Rust logging. Preserved C++ dashboard and outdoor GPS evidence (946fb37); switched to agent/bringup. Closed both dashboard windows to release COM3. C++ baseline host suite 35/35 PASS.
- Existing Rust logger uses GPIO SPI on the built-in slot and embedded-sdmmc FAT; it already routes flight sensor CSV to LOGnnnn.CSV. Adding lifecycle/readback controls and testing real storage. Changed self-test to exclusively create a fresh TESTnnnn.BIN so it cannot overwrite an existing SDTEST.BIN.

## 2026-12-05 - Claude: SD logger fixed on hardware, radio lab added

- Root cause of `card_init:Transport`: `BitBangSpi::transaction` raised CS after every transaction and clocked an extra 0xFF with CS high. `embedded-sdmmc` 0.10 makes one `SpiDevice` transaction per response byte, so the card's R1 replies were clocked out while deselected and lost (SD spec: CS must stay low for command + response + data). Fix in `firmware/src/platform/sd.rs`: CS held low after the 80 wake clocks (card is alone on the pins), MISO sampled at the end of the high phase, fast clock 40-cycle half period (~4 MHz) instead of 0, `DelayNs` uses the GPT clock for >= 1 us, and `#sd_diag` now says why init failed (`replies=0` = card missing/not seated; volume error = not FAT16/32).
- The C++ SD.h probe failing too was NOT evidence of a bad card: after the Rust firmware sends CMD0 in SPI mode the card stays in SPI mode until power is removed, so SDIO can't see it. `tools/hw_tests/sd_check/run.bat` tests SDIO first and then an SPI-mode probe, and says which case it is.
- Hardware PASS (Advait ran `tools/run/sd_logger_test.bat`, bench_results/sd/20261205-133414): `#sd_diag,card_mb=503 type=Some(SD2) mounted`, `sdtest` ok 1 MiB verified, write 166.8 kB/s, read 450.2 kB/s; LOG0000.CSV created; 0 errors at 200 lines/s (10.6 kB/s) and 2000 lines/s (ceiling ~39 kB/s); worst write/flush 63 ms. Report said FAIL only because the boot-time sdtest line arrived before the schema (unparsed) and the limits were SDIO numbers; `bench_plans.py` now sends `sdtest` after connecting and uses SPI-mode limits (re-run pending).
- Added the radio lab: `tools/radio_lab.bat` / `radio_lab.py` (+ `radio_lab_model.py`) and firmware `tools/hw_tests/radio_lab`. Teensy = handset for XR1 A and FC for XR1 B; keyboard RadioMaster Pocket (Mode 2, SA-SE, S1); text up via CRSF extended frames to 0xC8 (ELRS 3.6.4 forwards these over the air), text/replies/pong down via FC telemetry; simulated FC applies modes/rules.rs and sends flight-mode telemetry; ping gives exact up/down latency. Downlink RSSI decode fixed (TX sends raw int8: 250 = -6 dBm, not -250). Logic verified on a host simulation of the firmware + fake ELRS link; hardware run pending.
- New helpers: `tools/hw_tests/pio_upload_shared.py` (hw_tests sketches get the 3-try upload with soft reboot), `tools/serial_session.py` (record serial to a file until a pattern).
- Uncommitted (Claude can't run git on this PC): run `python tools/test.py`, then commit sd.rs, bench_plans.py and the new tools on agent/bringup.
- Rough end-to-end architecture on the test bench (Advait asked for sensors -> state estimate -> dummy controller -> motor outputs, viewable in the UI): `tools/hw_tests/test_bench/src/pipeline.h` runs at 100 Hz using the C++ branch's AhrsEstimator, Manual/Stabilize/Failsafe controllers + PID, Mixer (V0 defaults ch1 aileron, ch2 elevator, ch3 throttle, ch4 rudder) and ServoOutputs (50 Hz PWM on pins 2 3 4 5 6 15 22 23 28 29 36 37), copied unchanged into test_bench/src. No arming: SB (ch6) up = MANUAL, mid/down = STABILIZE, RC from XR1 B older than 500 ms = FAILSAFE. Outputs are held at the mixer's safe pulses (surfaces 1500 us, throttle 1000 us, unused off) unless the PC keeps sending `out live` (each lasts 600 ms) AND RC is fresh; `out safe`, Esc, closing the UI, USB loss or RC loss all return to safe; `sdtest` forces safe before blocking. Streams `est`, `ctrl`, `mix`, `pwm` (with schemas) and `#mode` / `#out`. The radio lab's fake FC arming state machine is gone; the handset screen now shows the real controller mode. UI: new "Architecture (live)" tab (block diagram with live values, attitude indicator, LIVE/SAFE toggle with a props-off confirmation). Verified on the host sim (real pipeline code + fake sensors/ELRS): MANUAL/STABILIZE switching, live outputs following the sticks, safe after hold expiry and Esc. Needs one firmware upload; not yet run on hardware.
- UI fixes from Advait's testing: keys now read by physical position (his PC uses Dvorak, so W/S/D arrived as comma/o/e), a FlightKeys bindtag stops focused buttons/tabs eating Space and arrows; new Packets tab logs every key, sent channel set, received set (matched against what was sent), message and link report, also to `packets.csv`; arming text removed from the UI.
- Evening: pipeline built and uploaded fine on hardware (18:35). Advait: changing a sensor graph froze the UI. Cause (from his ui.log / serial.log / packets.csv, which all stop together): with the ttk Combobox dropdown open, Tk's `focus_get()` raises `KeyError: 'popdown'`; `draw()` called it every tick via `typing()`, so the tick loop died (no data, no reconnect). Fixed by reading the focus path with `tk.call("focus")` + `winfo class` and by making the tick loop, every line handler and every panel draw catch and log exceptions (ui.log `[bug]`) instead of dying.
- UI rebuilt to be simpler (Advait's request): top bar = port, Connect, Upload firmware, one coloured dot per module; tabs Sensors (one canvas per sensor with its own live graph + big number, attitude circle with sky/ground, update-rate bars with restart links, baro height with "zero here"), Radio (handset, sent-vs-received bars, link quality/RSSI graph, controller strip, messages, packet log), SD card, Console. Architecture tab, plot dropdown and separate Packets tab removed; auto-ping dropped.
- Motor outputs removed again (Advait: "remove the motor stuff"): `pipeline.h` keeps the estimator + controllers and reports `est` / `ctrl` (no `live` field, no `mix` / `pwm` streams, no `out live|safe`). `algorithms/mixer.*` and `drivers/servo/servo_outputs.*` are still in test_bench/src but nothing uses them; delete them when convenient (Claude can't delete files on this PC).
- New `sd_lab.h` + SD card tab: `sd info|ls|write|read|rm|rec start|stop` (see the header). Writes only go to /BENCH (the card is the Pocket's EdgeTX card); reads anything (text, or a hex dump of the first 512 bytes for binary files). Recording writes a 20 Hz CSV (`t_ms,roll_deg,pitch_deg,yaw_deg,alt_m,pressure_pa,diff_pa,airspeed_mps,distance_mm,sats`) in 1 KB chunks, syncs every 2 s and reports `sdrec` at 2 Hz; on stop the UI reads the file back over USB and plots it. Write line -> auto read-back -> checks the last line matches. Speed test = the existing `sdtest`. Verified on the host sim with a file-backed fake SdFat (`/home/claude/sim/SdFat.h`, Claude's sandbox only). Not yet compiled for the Teensy (toolchain download blocked in the sandbox): first Upload will tell.
- UI tested on the sim (every button, keys, SD write/read/record/delete/speed test, disconnect/reconnect, the dropdown left open) and with 60 s of Advait's real serial.log replayed at real rate while mashing keys/tabs: 0 errors, Sensors-tab redraw ~13 ms (p95) every 200 ms.
- 19:17 Advait: "SD card writing doesn't work". serial.log: the board still ran the 18:35 build (no Upload after the new files landed), so every `sd ...` got `#error,unknown command`. UI now spots older test bench firmware (no `sdrec` field list, or an `sd` command answered with unknown command): yellow Upload button, "old firmware, click Upload firmware" pill, SD tab explains, SD buttons refuse with that message. Field lists are cleared on every connect.
- Added the all-in-one test bench (Advait asked for one UI for every module): `tools/test_bench.bat` / `test_bench.py`, firmware `tools/hw_tests/test_bench` = the C++ branch's sensor drivers (recovered from 946fb37: BNO085, MS5611, MS4525DO, VL53L1X, PA1010D, console) + `radio_lab.h` + `sd_check.h` (shared with the radio_lab and sd_check sketches). Status strip per module, Sensors/Radio/SD/Console tabs, every button reports its result in a status bar and `bench_results/test_bench/<time>/ui.log`. Built and uploaded on hardware at 13:54 (upload OK on attempt 2); the first UI didn't reconnect after the upload (stale COM name), fixed to fall back to any Teensy port. Hardware readings not yet confirmed.
- Uncommitted (Claude can't run git on this PC): run `python tools/test.py`, then commit sd.rs, bench_plans.py and the new tools on agent/bringup.


## 2026-12-06 - Claude: Rust SD driver moved to 4-bit SDIO

- Advait asked for a Rust SDIO driver (the bit-banged SPI one measured 167 kB/s write / 450 kB/s read and topped out near 40 kB/s of logging). Ported SdFat's Teensy 4 SDIO algorithm (`SdioTeensy.cpp`) to Rust, polling only, no DMA/interrupts.
- `autopilot/src/drivers/sdio/` = the protocol (start-up CMD0/8/ACMD41/2/3/9/7/ACMD6/CMD16, 386 kHz then 24.75 MHz from the 198 MHz uSDHC1 root, 4-bit bus, single/multi-block read and write with auto CMD12, busy wait on DAT0, error recovery with CMD/DATA line resets + CMD12). It talks to the controller through a small `Registers` trait, so it runs on the PC against `tests.rs`'s fake uSDHC + card model (SDSC v1/v2, SDHC, missing card, busy card, data errors): 11 host tests, all in `cargo test -p autopilot` (141 pass).
- `firmware/src/platform/sdio.rs` = Teensy glue: pads 42-47 set up like SdFat (ALT0, DSE 7, fast, 47k pull-ups on CMD/DATA, keeper on CLK), `Registers` over USDHC1 via imxrt-ral, and the `embedded-sdmmc` `BlockDevice`. `sd.rs` (the logger, LOGnnnn.CSV, PARAMS.TXT) is unchanged apart from the card type; the old SPI driver moved to `sd_spi.rs` and is still there with `--features sd-spi`.
- `sdtest` now also does a raw 16-block read speed test and reports the bus: `sdtest,ok,kib,write_kBps,read_kBps,raw_read_kBps,bus`. Bench plan `sd` uses SDIO limits (must at least match the SPI numbers); new plan `sd_spi` + `tools/run/sd_logger_test_spi.bat` + PlatformIO env `bench_sd_spi` run the same test on the old driver for a side-by-side.
- Builds for the Teensy (flight, bench sd, bench sd + sd-spi, selftest). Not yet run on hardware: first `tools/run/sd_logger_test.bat` will tell. If the card doesn't answer right after any SPI-mode firmware, unplug the Teensy once.
- Still one block per command through the filesystem (embedded-sdmmc caches one block). Fast logging next: preallocated contiguous file + multi-block CMD25 writes from a RAM ring buffer.
- Radio: Advait's Pocket -> XR1 B link is ELRS normal mode, so XR1 B outputs CRSF (what the C++ test bench reads). The Rust radio driver expects MAVLink at 460800, so either switch the link to ELRS MAVLink mode (Lua: Other Devices -> XR1 B -> serial protocol MAVLink, then Link Mode -> MAVLink with the RX off) or add a CRSF parser to the Rust side. `tools/pocket_monitor.bat` shows the Pocket's channels in a terminal (C++ test bench firmware).
- Dashboard (`tools/test_bench.py`) now also works with the Rust flight firmware (Advait wanted a Rust build he can check in the same UI). New top-bar button "Upload Rust flight" runs `pio run -e flight -t upload` from the repo root (cargo on PATH); "Upload firmware" still uploads the C++ test bench. The UI recognises `#hello,flight,rust,...` (pill "Rust flight firmware") and: Sensors tab and update rates work unchanged (the Rust streams use the same names/fields as the C++ ones); Radio tab shows the Rust `rc` stream (MAVLink RC, ch1-8) on the Pocket view and a MAVLink link panel from the `radio` stream, with the Pocket MAVLink-mode steps when nothing arrives (XR1 B in CRSF mode = no data, expected); controller strip shows the Rust `ctrl` state/armed/commands; SD tab shows the Rust logger (`sd` stream: KB written, kB/s, slowest write, errors, dropped lines, file name and the new `#sd_diag` card/bus line), "Check card" = `sd status`, the record button becomes Stop logging / Start new log, and stopping reads the file back with `sd verify`. C++-only actions (keyboard RC, text up/down, ping, SD write/list/read/speed test) explain that they need the C++ firmware instead of sending unknown commands. Flight SD task prints `#sd_diag` at boot and on `sd status`.
- Tested against a fake Rust board on a pty that replays the real 2026-11-30 flight session.log and answers the console like firmware/src/flight (with and without MAVLink RC): 0 UI errors; C++ regressions (old/new firmware detection, Pocket mode, full test) still pass. Not yet run on hardware.
- 01:25 hardware (Advait, bench_results/test_bench/20261206-012046): **4-bit SDIO works on the Teensy.** Rust flight firmware: `#sd_diag,card_mb=503 type=SDSC v2 (<=2 GB) bus=sdio4 clock_khz=24750 mounted`, logging LOG0001.CSV at ~16 kB/s (everything the firmware prints), slowest write 29-60 ms, no new errors. The first minutes said `card_init:no answer to CMD55` while the card was out of the slot; the logger's 5 s retry picked it up once it was back in. **MAVLink RC works too:** Pocket switched to ELRS MAVLink mode, XR1 B -> Teensy ~190 MAVLink msgs/s, `rc` stream follows the sticks/switches, radio health ok. Dashboard fixes from this run: the packet log now logs RECV rows from the Rust `rc` stream (it skipped them because it only ran for C++ firmware), and the SD dot/errors only count errors that are still increasing (the counter is a total since boot, so the 30 failed starts with no card kept it red). `sdio.rs` start-up failure text no longer repeats the hint (it overflowed the 256-byte diagnostic and cut off `bus=sdio4`).
- 01:30 Advait: the dashboard's restart links "don't work". They did send `restart <sensor>` and the Rust firmware answered ok, but (1) the BNO085's `begin()` on a running IMU only re-sends the report settings (meant for rate changes), so `restart imu` changed nothing; (2) health lines come once a second and the error count is a total since boot, so nothing on screen changed. Fix: new `I2cDevice::restart()` (defaults to `begin`), used by `I2cManager::restart`; the BNO085 overrides it with a full soft reset + configure (host test added, 141 pass). Dashboard: the clicked row shows "restarting...", its error count restarts from 0, and ~3 s later a status line says whether the data paused (= real reset), the new rate and any new errors. "zero here" -> "zero height" zeroes to the average of the last second, and the height number is a 0.5 s average (one MS5611 sample is about ±0.15 m of noise). Checked against the replayed 01:25 session with a fake board that pauses data on restart: "IMU restarted OK: data paused 363 ms ... 0 new errors".
