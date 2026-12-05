# Device drivers

This page answers: how each device is wired, started, read and recovered, and what the radio sends and accepts.

Checked against the code on 2026-12-05.

## Wiring

The two versions put the GPS and the radio on different UARTs. The same board wiring cannot run both versions without swapping the two cables.

| Device | C++ | Rust |
|---|---|---|
| GPS, PA1010D | `Serial2`, RX pin 7, TX pin 8 | `Serial1` = LPUART6, RX pin 0, TX pin 1 |
| ELRS radio, MAVLink | `Serial1`, RX pin 0, TX pin 1 | `Serial2` = LPUART4, RX pin 7, TX pin 8 |
| I2C sensors | `Wire`, SDA 18, SCL 19 | LPI2C1, SDA 18, SCL 19 |
| VL53L1X XSHUT | pin 32 | pin 32 |
| Servo outputs 1 to 12 | pins 2, 3, 4, 5, 6, 15, 22, 23, 28, 29, 36, 37 | same |
| microSD | built-in slot, SDIO | built-in slot, pins 42 to 47 driven as bit-banged SPI |

From: [board_pins.h](../cpp/src/config/board_pins.h), [flight_main.cpp](../cpp/src/app/flight_main.cpp), [board.rs](../rust/firmware/src/board.rs)

## Health

Every device has a health state. The control task uses only devices whose state is `ok`.

| State | Meaning |
|---|---|
| off | not started |
| starting | started, no good sample yet |
| ok | a good sample arrived within the stale time |
| stale | was ok, but no good sample within the stale time |
| fault | 5 errors in a row by default, or a failed start |

From: [health.h](../cpp/src/core/health.h), [health/mod.rs](../rust/autopilot/src/core/health/mod.rs)

| Device | Health name | Stale after |
|---|---|---|
| BNO085 | `imu` | 100 ms |
| MS5611 | `baro` | 200 ms |
| MS4525DO | `airspeed` | 200 ms |
| VL53L1X | `range` | 500 ms |
| GPS | `gps` | 2000 ms |
| Radio | `radio` | 1500 ms |

From: [bno085.h](../cpp/src/drivers/bno085/bno085.h), [ms5611.h](../cpp/src/drivers/ms5611/ms5611.h), [ms4525do.h](../cpp/src/drivers/ms4525do/ms4525do.h), [vl53l1x.h](../cpp/src/drivers/vl53l1x/vl53l1x.h), [gps_nmea.h](../cpp/src/drivers/gps/gps_nmea.h), [mavlink_radio.h](../cpp/src/drivers/radio/mavlink_radio.h), [device/mod.rs](../rust/autopilot/src/drivers/device/mod.rs)

The console command `restart <device|all>` asks the task that owns the device to start it again.

## BNO085 IMU, I2C 0x4A

The IMU is the AHRS: attitude and heading reference system. It fuses its own sensors and reports a rotation quaternion.

| Step | C++ | Rust |
|---|---|---|
| Library | Adafruit BNO08x | own SHTP code |
| Start | probe the address, close any open session, open, disable the unused rotation report, enable the chosen rotation report and calibrated gyro at `1e6 / imu.rate_hz` µs | soft reset on SHTP channel 1, wait 300 ms, drain, send set-feature 0xFD on channel 2 for the rotation report (0x05, or 0x08 for game rotation) and gyro (0x02) |
| Start time | blocks the sensors task for a few hundred ms | steps run from the poll, no blocking wait |
| Failed start | fault, retry after 1 s | fault, retry after 1 s |
| Read | up to 8 events per poll | 4-byte header, then the packet, at most 252 bytes. Poll every `max(interval / 4, 1 ms)`. |
| Units | from the library | quaternion Q14, gyro Q9 |
| Sample | one per rotation report, with the latest gyro values | same |
| Check | a quaternion whose squared norm is outside 0.81..1.21 is an error | same; 10 such errors in a row cause a reset |
| Accuracy | status bits & 3 | same |
| Sensor reset seen | enable the reports again | configure again |
| Silent for `imu.timeout_ms` | start again | reset |
| Unused rotation report | disabled | not disabled |

From: [bno085.cpp](../cpp/src/drivers/bno085/bno085.cpp), [bno085/mod.rs](../rust/autopilot/src/drivers/bno085/mod.rs), [shtp.rs](../rust/autopilot/src/drivers/bno085/shtp.rs)

## MS5611 barometer, I2C 0x77

| Step | Both versions |
|---|---|
| Reset | command 0x1E, wait 3 ms |
| Calibration | read 8 PROM words at 0xA0 + 2·i, check CRC-4. A blank PROM or a bad CRC is a fault, retried after 500 ms. |
| Measure | convert D2 temperature (0x50 + offset), read ADC (0x00), then convert D1 pressure (0x40 + offset), read ADC |
| Temperature | measured again every `baro.temp_every` pressure samples |
| Errors | an ADC value of 0 is an error. One error repeats the conversion after 1 ms. 5 in a row: fault, reset after 500 ms. |
| Output | datasheet compensation with the second-order correction below 20 °C and below −15 °C. Pressure in Pa, temperature in °C. |

From: [ms5611.cpp](../cpp/src/drivers/ms5611/ms5611.cpp), [ms5611/mod.rs](../rust/autopilot/src/drivers/ms5611/mod.rs)

| `baro.osr` | Command offset | C++ wait | Rust wait |
|---|---|---|---|
| 256 | 0 | 1 ms | 600 µs |
| 512 | 2 | 2 ms | 1170 µs |
| 1024 | 4 | 3 ms | 2280 µs |
| 2048 | 6 | 5 ms | 4540 µs |
| 4096 | 8 | 10 ms | 9040 µs |

From: [ms5611.cpp](../cpp/src/drivers/ms5611/ms5611.cpp), [ms5611/mod.rs](../rust/autopilot/src/drivers/ms5611/mod.rs)

## MS4525DO airspeed, I2C 0x28

| Step | Both versions |
|---|---|
| Read | 4 bytes every `air.period_ms`, default 20 ms |
| Status | top 2 bits of byte 0. 2 = stale, skipped. 1 or 3 = error. |
| Raw values | 14-bit bridge, 11-bit temperature |
| Pressure | `(bridge − low × 16383) × (2 × R) / (span × 16383) − R` Pa, with R = `air.range_psi` × 6894.757. Type A: low 0.10, span 0.80. Type B: low 0.05, span 0.90. Negated if `air.reverse` = 1. |
| Temperature | `raw × 200 / 2047 − 50` °C |
| Zero | if `air.zero_pa` is 0, the first 50 good readings are averaged and used as the offset. No samples are published during zeroing, about 1 s at 20 ms. |
| Airspeed | `sqrt(2 × dp / air.density)` m/s, 0 if dp ≤ 0 |
| Errors | counted. 5 in a row set the health to fault until the next good reading. The driver does not restart the sensor. |

From: [ms4525do.cpp](../cpp/src/drivers/ms4525do/ms4525do.cpp), [ms4525do/mod.rs](../rust/autopilot/src/drivers/ms4525do/mod.rs)

C++ stores the measured zero in `air.zero_pa`. Rust keeps it inside the driver.

## VL53L1X rangefinder, I2C 0x29

| Step | C++ | Rust |
|---|---|---|
| Library | Pololu VL53L1X | VL53L1X ULD crate |
| Start | XSHUT low 10 ms, wait 5 ms, init with a 50 ms I2C timeout | XSHUT low 10 ms, check boot every 2 ms for up to 100 ms |
| `range.mode` | 0 Short, 1 Medium, 2 Long | 0 Short, 1 and 2 Long |
| Timing | budget `range.budget_ms`, `startContinuous(max(period, budget))` | budget and inter-measurement period |
| Read | when data is ready | checks every 5 ms |
| Failed start | fault, retry after 1 s | fault, hold in reset, retry after 1 s |
| No data for 1000 ms | fault, start again | fault, hold in reset |
| Status ≠ 0 | published and logged as an invalid reading, not counted as ok | same |

From: [vl53l1x.cpp](../cpp/src/drivers/vl53l1x/vl53l1x.cpp), [vl53l1x/mod.rs](../rust/autopilot/src/drivers/vl53l1x/mod.rs)

## GPS, PA1010D, NMEA over UART

| Step | Both versions |
|---|---|
| Start | at 9600 baud, send `PMTK314` (RMC and GGA only), `PMTK220` with `1000 / gps.rate_hz` ms, `PMTK251` with `gps.baud`. Switch the UART to `gps.baud` 100 ms later. |
| Read | at most 256 bytes per poll |
| Sentences | RMC and GGA. Bad checksums are counted. |
| Sample | one per RMC epoch |
| `fix` | GGA quality if GGA has the same time as RMC, else 1 if RMC is valid, else 0 |
| Units | coordinates from ddmm.mmmm to degrees, speed knots × 0.514444 to m/s |
| Silent for 3 s | an error, and the UART switches to the other baud |

From: [gps_nmea.cpp](../cpp/src/drivers/gps/gps_nmea.cpp), [nmea_parser.cpp](../cpp/src/drivers/gps/nmea_parser.cpp), [gps/mod.rs](../rust/autopilot/src/drivers/gps/mod.rs), [nmea.rs](../rust/autopilot/src/drivers/gps/nmea.rs)

On restart, C++ keeps talking at the module's current baud. Rust starts again from 9600 baud.

## Radio, ELRS receiver, MAVLink v2 over UART

RC means radio control: the pilot's stick and switch values. The ELRS receiver sends them as MAVLink messages at `radio.baud`, default 460800.

Messages accepted:

| Message | Action |
|---|---|
| `RC_CHANNELS_OVERRIDE` | any target id is accepted. Channels 1 to 4 must be 800 to 2200 µs, else it is an error; 50 in a row set the radio to fault. Channels 5 to 8 outside that range keep their previous value. |
| `RADIO_STATUS` | stores `rssi` and `remrssi`, and marks the radio healthy even without sticks |
| `HEARTBEAT` from a ground station | `gcs_seen` = 1 for 3 s |
| `PARAM_REQUEST_LIST` | if the target system matches, sends every parameter as `PARAM_VALUE`, 10 per s |
| `PARAM_REQUEST_READ` | if the target system matches, sends one `PARAM_VALUE`, by index, or by name when the index is negative |
| `PARAM_SET` | if the target system matches, sets the value with the same checks as the console, then replies with the value in effect |
| `COMMAND_LONG` 400, arm or disarm | if the target system matches, queues ArmRequest when param1 > 0.5, else DisarmRequest. Replies `ACCEPTED`. The state machine guards can still refuse. `sys.console_arm` is not checked. |
| `COMMAND_LONG`, other | replies `UNSUPPORTED` |

From: [mavlink_radio.cpp](../cpp/src/drivers/radio/mavlink_radio.cpp), [telemetry.cpp](../cpp/src/services/telemetry.cpp), [radio/mod.rs](../rust/autopilot/src/drivers/radio/mod.rs), [mavlink.rs](../rust/autopilot/src/drivers/radio/mavlink.rs), [telemetry/mod.rs](../rust/autopilot/src/services/telemetry/mod.rs)

Messages sent. System id `radio.sysid`, component id 1.

| Message | Rate | Content |
|---|---|---|
| `HEARTBEAT` | 1 Hz | type fixed wing, autopilot generic, custom-mode flag plus armed flag when armed, `custom_mode` = flight state number, status active when armed else standby |
| `SYS_STATUS` | 1 Hz | gyro, absolute pressure, differential pressure, GPS and RC sensors present; health bits from device health; load = `loop_us / 10` |
| `ATTITUDE` | `tel.att_hz`, default 10 Hz | roll, pitch, yaw, rates in rad and rad/s. Only while attitude is valid. |
| `GLOBAL_POSITION_INT` | `tel.pos_hz`, default 5 Hz | lat and lon × 1e7, GPS altitude and relative altitude in mm, heading in cdeg. Only while GPS is valid. |
| `VFR_HUD` | `tel.hud_hz`, default 5 Hz | airspeed, ground speed, heading from yaw, throttle %, altitude |
| `GPS_RAW_INT` | `tel.gps_hz`, default 2 Hz | fix type 3 when GPS is valid, else 1; position, speed, course |
| `PARAM_VALUE` | 10 per s | during a parameter list |
| `COMMAND_ACK` | on each `COMMAND_LONG` | result |

From: [telemetry.cpp](../cpp/src/services/telemetry.cpp), [telemetry/mod.rs](../rust/autopilot/src/services/telemetry/mod.rs)

A message is dropped and counted in `tx_drops` when the UART transmit buffer has no room for it.

| Item | C++ | Rust |
|---|---|---|
| MAVLink code | the generated C library | own parser and encoder |
| Frames accepted | as the library parses them | v1 and v2; unknown message ids are dropped |
| Frames sent | v2 from the library | v2, with trailing zero bytes of the payload trimmed |
| `rx_drops` | the library's `packet_rx_drop_count` | CRC errors |
| RC health bit in `SYS_STATUS` | set if RC was ever received | set if RC arrived in the last 1 s |
| Read per poll | at most 512 bytes | at most 512 bytes |

From: [mavlink_radio.cpp](../cpp/src/drivers/radio/mavlink_radio.cpp), [mavlink_radio.h](../cpp/src/drivers/radio/mavlink_radio.h), [flight_main.cpp](../cpp/src/app/flight_main.cpp), [radio/mod.rs](../rust/autopilot/src/drivers/radio/mod.rs), [mavlink.rs](../rust/autopilot/src/drivers/radio/mavlink.rs), [radio.rs](../rust/firmware/src/flight/tasks/radio.rs)

## microSD card

| Item | C++ | Rust |
|---|---|---|
| Interface | SDIO, `SD.begin(BUILTIN_SDCARD)` | bit-banged SPI on pins 42 to 47, `embedded-sdmmc` |
| File | new `LOGnnnn.CSV` per boot | same |
| Writes | as lines arrive | in 2048-byte chunks |
| Flush | every 1000 ms | every 1 s |
| Retry after failure | every 5 s | every 5 s |
| `kbps` in the `sd` line | bytes per ms, which is kB/s | same |

From: [sd_logger.cpp](../cpp/src/services/sd_logger.cpp), [sd.rs](../rust/firmware/src/platform/sd.rs), [flight_main.cpp](../cpp/src/app/flight_main.cpp), [sd task](../rust/firmware/src/flight/tasks/sd.rs)

## Servo outputs

PWM means pulse-width modulation: the servo reads the width of a pulse sent every frame. See the outputs section of [CONTROL.md](CONTROL.md). On a Rust panic, the panic handler drives all servo pins low and resets the board ([panic_handler.rs](../rust/firmware/src/panic_handler.rs)). The C++ source has no handler of this kind.
