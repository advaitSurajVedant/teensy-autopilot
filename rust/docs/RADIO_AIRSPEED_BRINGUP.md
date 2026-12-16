# XR1 and MS4525DO bring-up

## Identify the interfaces first

XR1 is a receiver with UART signals. Its normal CRSF protocol is different from the MAVLink protocol implemented here. Configure MAVLink deliberately; there is no CRSF parser or automatic receiver flashing/binding in this firmware. The Teensy initializes its UART; it does not set RF frequency, bind phrases, regional settings, handset channels or firmware targets.

MS4525DO is a pressure sensor family with I2C/SPI variants. The existing Rust driver is for I2C, address 0x28, differential +/-1 psi, type A by default. A product advertised as PX4-compatible does not imply UART. Confirm the carrier's connector labels and full sensor part number before connecting power. A UART bridge would require its own documented framing and driver; do not connect its TX/RX to I2C pins.

## Wiring and setup

- XR1 TX -> Teensy 0 (RX1); XR1 RX -> Teensy 1 (TX1); common GND. RadioMaster specifies 5 V receiver power; UART signals must be Teensy-compatible 3.3 V, not 5 V logic.
- Verified I2C airspeed variant: SDA -> 18, SCL -> 19, common GND. Supply voltage depends on the purchased part/carrier; do not infer 3.3 V or 5 V from the family name. Ensure bus pull-ups do not drive Teensy pins to 5 V.
- GPS stays on pins 7/8.
- One XR1 plus the Pocket's compatible ELRS transmitter supports bidirectional RC/telemetry. Two XR1 receivers are not a supported transmitter/receiver test pair. A second ground-side external ELRS TX module is a different device and needs identification before a second Teensy UART is assigned.
- Follow the official ELRS version-specific instructions: v3 configures RX serial protocol via Other Devices, then TX Link Mode while RX is off; v4 can configure RX protocol automatically from TX mode. MAVLink UART is 460800 8N1, full duplex, uninverted. Target SysID must match `radio.sysid` (default 1). Bind and verify the handheld link first.
- This codec does not authenticate MAVLink signatures. Signed frames are consumed safely and rejected, never treated as authenticated commands.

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

For a two-radio-on-Teensy fixture, first identify an actual TX-capable module and its supported host interface. Then allocate a free hardware UART in board.rs, create a bench-only target owning both ports, issue read requests on the ground side and require matching replies on that same side through the RX/Teensy telemetry service. Never wire two TX outputs together. This fixture is pending hardware identification, not implemented or verified.

## Airspeed reference review

The existing C++ branch and Rust driver use four-byte data fetches, 14-bit pressure, 11-bit temperature, 10..90% (A) or 5..95% (B) transfer spans. PX4 also validates fresh/stale packet status and uses a measurement request / delayed read sequence in its current driver. That sequence is not blindly applied to an unidentified carrier/variant: test fresh-sample production on the real module first. PX4's pressure sign follows its tubing convention; our explicit air.reverse setting preserves the user's convention.

Stale, reserved and fault data never become a new sample or calibration input. Changes to pressure range/type/direction/zero calibration reset the old zero; rate-only changes preserve it. Default air.period_ms=20 (50 Hz requested), allowed 5..1000 ms; actual fresh sample rate must be measured. Keep both pressure ports at equal pressure while zeroing. A still-air test establishes offset, not calibrated airspeed accuracy.

## Sources reviewed

- [RadioMaster XR1 specifications](https://radiomasterrc.com/collections/tax-manual/products/xr1-nano-multi-frequency-expresslrs-receiver)
- [ExpressLRS MAVLink configuration](https://www.expresslrs.org/software/mavlink/)
- [TE MS4525DO interface / example differential part](https://www.te.com/en/product-4525DO-DS3AI001DP.html)
- [PX4 MS4525DO implementation](https://github.com/PX4/PX4-Autopilot/blob/main/src/drivers/differential_pressure/ms4525do/MS4525DO.cpp)
- [MAVLink common messages](https://mavlink.io/en/messages/common.html)
- Local original cpp-freertos/v1: src/drivers/ms4525do/ms4525do.cpp and src/drivers/radio/mavlink_radio.cpp; read without modifying that branch.
