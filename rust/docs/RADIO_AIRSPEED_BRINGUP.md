# Radio and airspeed sensor

How the XR1 receiver and the MS4525DO airspeed sensor are set up, and what each test proves. Both work on the
breadboard. Wiring: [../../docs/WIRING.md](../../docs/WIRING.md).

## Receiver: RadioMaster XR1 Nano

- The Rust firmware reads **MAVLink** from it: 460800 baud, 8N1, both directions. The C++ test bench reads **CRSF**.
  Which one the receiver sends is an ExpressLRS setting: [how to switch](../README.md#radio-link-mode). The Rust
  firmware has no CRSF parser.
- The "Target SysID" in ExpressLRS has to match `radio.sysid` (1 by default), or the firmware ignores the sticks.
- The firmware doesn't set the radio frequency, the binding phrase or the channel order. Those are set on the
  Pocket and the receiver. Bind them and check the link first.
- Signed MAVLink frames are dropped, because there is no signing key to check them with.
- The radio can be tested without a handset: flash a second XR1 as a transmitter and run the
  [loopback test](../tools/hw_tests/elrs_loopback/README.md). It passed on 2026-12-01 with 1268 of 1268 stick
  checks matching.

## Airspeed: MS4525DO

- It's on I2C at address 0x28. The driver expects a ±1 psi sensor with output type A by default. Change
  `air.range_psi` and `air.type` if the part is different.
- The breadboard runs it from 3.3 V. The exact module isn't identified, so check its label before giving it
  anything else, and make sure its pull-ups never put 5 V on SDA or SCL.
- It zeroes itself at startup from 50 readings, so keep air off the pitot tube while the board boots.

## Test layers and what each proves

| Check | Command / action | Evidence and limit |
|---|---|---|
| Driver logic | `python tools/test.py radio` and `python tools/test.py ms4525` | C-library golden frames, framing, restart, targeting, calibration, status and transfer calculations; no RF |
| CPU | `python tools/test.py --board --only logic --yes` | Same cases run on Teensy |
| Receiver input | `python tools/test.py radio --board --yes` | Real RC frames from bound handset, within 3 seconds |
| Airspeed | `python tools/test.py ms4525 --board --yes` | Fresh pressure data, startup zero, plausible temperature, still-air output |
| Radio bench | `python tools/bench.py run radio --auto --no-plot` | RC stream, health, local telemetry queue; arrange stick motion during its sticks phase |
| Ground return path | `python tools/radio_link_check.py --port COMx` | External TX ground COM port; repeated parameter read/reply plus vehicle heartbeat, report in bench_results/radio |
| Handheld telemetry | Discover sensors on Pocket and observe changing values | Physical downlink evidence; local Teensy TX counters do not prove this |
| Link loss/recovery | On bench_radio, turn handset off then on; capture RC timestamps | New RC must cease during loss and resume after binding; radio status alone must not refresh RC |

The round-trip tool requires `pyserial` and `pymavlink` (installed in the project venv). Use the ground-side external TX port, not Teensy USB CDC. It holds DTR low before opening on Windows. It sends only HEARTBEAT and PARAM_REQUEST_READ; never arm, RC override or parameter writes. At least three matching replies for both radio.baud and radio.sysid are required. It does not flash either module. Pocket internal-module USB is not automatically a MAVLink serial endpoint: a supported backpack/GCS path or an external TX is needed. The current tool supports serial only, not UDP backpack forwarding.

## Notes on the airspeed driver

The existing C++ branch and Rust driver use four-byte data fetches, 14-bit pressure, 11-bit temperature, 10..90% (A) or 5..95% (B) transfer spans. PX4 also validates fresh/stale packet status and uses a measurement request / delayed read sequence in its current driver. That sequence is not blindly applied to an unidentified carrier/variant: test fresh-sample production on the real module first. PX4's pressure sign follows its tubing convention; our explicit air.reverse setting preserves the user's convention.

Stale, reserved and fault data never become a new sample or calibration input. Changes to pressure range/type/direction/zero calibration reset the old zero; rate-only changes preserve it. Default air.period_ms=20 (50 Hz requested), allowed 5..1000 ms; actual fresh sample rate must be measured. Keep both pressure ports at equal pressure while zeroing. A still-air test establishes offset, not calibrated airspeed accuracy.

## Sources

- [RadioMaster XR1 specifications](https://radiomasterrc.com/collections/tax-manual/products/xr1-nano-multi-frequency-expresslrs-receiver)
- [ExpressLRS MAVLink configuration](https://www.expresslrs.org/software/mavlink/)
- [TE MS4525DO interface / example differential part](https://www.te.com/en/product-4525DO-DS3AI001DP.html)
- [PX4 MS4525DO implementation](https://github.com/PX4/PX4-Autopilot/blob/main/src/drivers/differential_pressure/ms4525do/MS4525DO.cpp)
- [MAVLink common messages](https://mavlink.io/en/messages/common.html)
- The C++ version's drivers: [ms4525do.cpp](../../cpp/src/drivers/ms4525do/ms4525do.cpp) and [mavlink_radio.cpp](../../cpp/src/drivers/radio/mavlink_radio.cpp)
