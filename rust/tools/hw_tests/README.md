# Arduino test programs

Small C++ programs for the Teensy, separate from the flight firmware. None of them drives the servo outputs.

| Folder | What it does | How to run it |
|---|---|---|
| `test_bench` | Every sensor, both XR1 radios and the SD card in one firmware. The dashboard shows it. | **Upload firmware** in the dashboard (`tools/test_bench.py`) |
| `sd_check` | Says whether the SD card and the slot work, without the Rust firmware | double-click `run.bat`, or `pio run -t upload` and `pio device monitor` in its folder |
| `elrs_loopback` | Tests two XR1s against each other ([guide](elrs_loopback/README.md)) | `flash_xr1s.py` or `upload.bat` in its folder |
| `elrs_bridge` | Lets the PC reach an XR1 through the Teensy, to flash it | `flash_xr1s.py` uploads it |
| `radio_lab` | `test_bench` with only the radio part, for when the sensor libraries don't build | `pio run -t upload` in its folder, then open the dashboard |

`test_bench/src/` has copies of the drivers and control code from `cpp/src/`. If you change one, change both.

## The radio in the dashboard

`test_bench` plays both ends of the radio link, for trying it without a Pocket:

| Teensy plays | Port | Radio |
|---|---|---|
| the handset | Serial4, pins 16 (RX) and 17 (TX), 400k baud | XR1 A, flashed as a transmitter |
| the flight controller | Serial1, pins 0 (RX) and 1 (TX), 420k baud | XR1 B, the normal receiver |

In the Radio tab:

- **Keys:** W/S throttle, A/D yaw, arrows pitch and roll, Shift for half throw, 1 to 4 for switches SA to SD, Space for
  SE, Esc for throttle 0 and all switches off. The blue dot is what you send, the orange ring is what arrived.
- **The received sticks** also go through the C++ estimator and controller. You can see what it would command, but it
  drives nothing.
- **Messages:** text sent up can be `led on`, `led off`, `led blink`, `echo <text>` or `status`, and the Teensy answers
  over the radio. **Ping** measures the delay each way. A message takes a few hundred ms.

Both XR1s have to be in normal (CRSF) mode for this ([how](../../README.md#radio-link-mode)).
