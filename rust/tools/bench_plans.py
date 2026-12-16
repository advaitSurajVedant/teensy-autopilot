"""What `bench.py run <device>` does for each peripheral.

Each plan has:
    setup       wiring steps, shown before anything happens
    steps       what runs, in order:
        ("phase", name, seconds, "what to do")  record data tagged `name`; the text
                                                 is shown on screen with a countdown
        ("cmd", "set baro.osr 256")              console command (recorded in the log)
        ("prompt", "text")                       you do something, then press Enter
                                                 (skipped with --auto, and so are the
                                                 phase right after it and its checks)
    plots       live graphs: (title, stream, [fields])
    checks      compare each phase against limits (benchlib.Checker)
    troubleshoot  what to look at when a check fails

Limits are deliberately loose: they prove the device talks, produces plausible
data at the configured rate, and reacts to config changes. Tighten them once you
have real numbers from your hardware (the reports show the measured values).
"""
from dataclasses import dataclass, field
from typing import Callable

I2C_WIRING = ["SDA -> Teensy pin 18, SCL -> pin 19, GND -> GND",
              "The other I2C sensors can stay plugged in. If the test fails, unplug them to rule them out"]


@dataclass
class Plan:
    env: str           # PlatformIO environment to upload
    device: str        # device name in health lines
    summary: str
    steps: list
    checks: Callable
    needs: str = ""    # one-line summary of what to connect
    needs_person: bool = False  # refuse --auto
    setup: list = field(default_factory=list)
    plots: list = field(default_factory=list)
    troubleshoot: list = field(default_factory=list)


# ---------------------------------------------------------------- MS5611 barometer
def baro_checks(c):
    for phase in ("default", "osr_256"):
        c.health(phase, "baro")
        c.field(phase, "baro", "pressure_pa", "median", 70000, 110000)
        c.field(phase, "baro", "temp_c", "median", -10, 60)
    c.rate("default", "baro", 40, 150)
    c.rate("osr_256", "baro", 60, 5000)
    c.field("default", "baro", "pressure_pa", "std", 0, 8, key="noise", note="at rest, OSR 4096")
    c.field("osr_256", "baro", "pressure_pa", "std", 0, 60, key="noise")
    c.compare("default", "osr_256", "baro.rate", ">", 1.5, "lower OSR -> faster sampling")
    c.compare("default", "osr_256", "noise", ">", 1.0, "lower OSR -> noisier pressure")
    c.meta("osr_256", "#param_set", "config change recorded in log")
    if c.s.stream("baro", "lift"):
        c.field("lift", "baro", "pressure_pa", "span", 5, 5000, note="raise/lower the board ~1 m")


BARO = Plan(
    "bench_baro", "baro", "MS5611 barometer (I2C 0x77)",
    [
        ("phase", "default", 10, "Leave the board on the desk. Don't touch it or breathe on the sensor."),
        ("cmd", "set baro.osr 256"), ("cmd", "restart baro"),
        ("phase", "osr_256", 8, "Still hands off: low oversampling, expect faster and noisier data."),
        ("cmd", "set baro.osr 4096"), ("cmd", "restart baro"),
        ("prompt", "Pick the board up. When you press Enter, slowly raise it ~1 m and lower it again over 10 s."),
        ("phase", "lift", 10, "Raise the board ~1 m ... then lower it back down. Pressure should dip ~12 Pa."),
    ],
    baro_checks, "GY-63 on I2C (3.3 V, SDA 18, SCL 19)",
    setup=["GY-63 (MS5611) VCC -> 3.3 V", *I2C_WIRING,
           "GY-63 PS pin high (I2C mode) and CSB low (address 0x77) - the GY-63 does this by default"],
    plots=[("Pressure (Pa)", "baro", ["pressure_pa"]), ("Temperature (C)", "baro", ["temp_c"])],
    troubleshoot=["state 'fault' / no samples: SDA/SCL swapped, no 3.3 V, or CSB high (address 0x76)",
                  "noise check fails: a draft or your hand near the sensor; cover it with foam"],
)


# ---------------------------------------------------------------- BNO085 AHRS
def quat_norm_ok(r):
    n = (r["qw"] ** 2 + r["qx"] ** 2 + r["qy"] ** 2 + r["qz"] ** 2) ** 0.5
    return abs(n - 1.0) < 0.02


def imu_checks(c):
    c.health("still", "imu")
    c.rate("still", "imu", 80, 120)
    c.fraction("still", "imu", quat_norm_ok, 0.99, "quaternion is unit length")
    for axis in ("gx_rps", "gy_rps", "gz_rps"):
        c.field("still", "imu", axis, "median", -0.05, 0.05, note="board at rest")
    c.health("rate_50", "imu")
    c.rate("rate_50", "imu", 40, 60)
    c.meta("rate_50", "#param_set", "config change recorded in log")
    if c.s.stream("imu", "rotate"):
        c.health("rotate", "imu")
        c.field("rotate", "imu", "gz_rps", "span", 0.5, 100, note="turn the board about its vertical axis")


IMU = Plan(
    "bench_imu", "imu", "BNO085 AHRS (I2C 0x4A)",
    [
        ("phase", "still", 10, "Keep the board flat and still. Gyro lines should sit on zero."),
        ("cmd", "set imu.rate_hz 50"), ("cmd", "restart imu"),
        ("phase", "rate_50", 6, "Still. The IMU is now set to 50 Hz (the data gets coarser)."),
        ("cmd", "set imu.rate_hz 100"), ("cmd", "restart imu"),
        ("prompt", "Hold the board flat. When you press Enter, twist it left and right (like a steering wheel lying flat)."),
        ("phase", "rotate", 8, "Twist the board left and right about the vertical axis. Watch gz_rps swing."),
    ],
    imu_checks, "BNO085 on I2C (3.3 V, SDA 18, SCL 19)",
    setup=["Put the board flat on the desk and let go of it.", "BNO085 VIN -> 3.3 V", *I2C_WIRING,
           "Address 0x4A (Adafruit default; DI/ADR pin not bridged)"],
    plots=[("Gyro (rad/s)", "imu", ["gx_rps", "gy_rps", "gz_rps"]),
           ("Quaternion", "imu", ["qw", "qx", "qy", "qz"])],
    troubleshoot=["'fault' right away: wiring, or the board is at 0x4B (ADR/DI pad bridged)",
                  "rate fails but 'board says' ~100 Hz: data lost on USB; close other serial monitors",
                  "gyro not zero at rest: wait for calibration (accuracy column) or the desk is vibrating"],
)


# ---------------------------------------------------------------- MS4525DO airspeed
def air_checks(c):
    c.health("rest", "airspeed")
    c.rate("rest", "airspeed", 35, 60)
    c.field("rest", "airspeed", "diff_pa", "median", -15, 15, note="zeroed at startup")
    c.field("rest", "airspeed", "temp_c", "median", -10, 60)
    c.rate("slow", "airspeed", 15, 25)
    c.meta("slow", "#param_set", "config change recorded in log")
    if c.s.stream("airspeed", "blow"):
        c.field("blow", "airspeed", "airspeed_mps", "max", 3, 100, note="blow into the pitot tube")


AIRSPEED = Plan(
    "bench_airspeed", "airspeed", "MS4525DO differential pressure (I2C 0x28)",
    [
        ("cmd", "restart airspeed"),
        ("phase", "rest", 10, "No airflow on the pitot. diff_pa should sit near 0."),
        ("cmd", "set air.period_ms 50"), ("cmd", "restart airspeed"),
        ("phase", "slow", 6, "Still no airflow. Now reading every 50 ms (20 Hz)."),
        ("cmd", "set air.period_ms 20"), ("cmd", "restart airspeed"),
        ("prompt", "When you press Enter, blow gently into the pitot's front (total pressure) port a few times."),
        ("phase", "blow", 8, "Blow into the pitot tip in short puffs. airspeed_mps should jump."),
    ],
    air_checks, "MS4525DO on I2C (3.3 V, SDA 18, SCL 19)",
    setup=["MS4525DO VDD -> 3.3 V", *I2C_WIRING,
           "Pitot tubes on: front (total) port -> the sensor's P1 / top port",
           "Keep moving air off the pitot (fans, AC): the first second is the zero calibration"],
    plots=[("Differential pressure (Pa)", "airspeed", ["diff_pa"]),
           ("Airspeed (m/s)", "airspeed", ["airspeed_mps"])],
    troubleshoot=["negative pressure when blowing: tubes swapped (or set air.reverse 1)",
                  "big offset at rest: airflow during the first second; restart airspeed"],
)


# ---------------------------------------------------------------- VL53L1X rangefinder
def range_checks(c):
    c.health("target", "range")
    c.rate("target", "range", 15, 25)
    c.fraction("target", "range", lambda r: r["status"] == 0, 0.8, "valid readings")
    c.field("target", "range", "distance_mm", "median", 150, 600, note="target held at ~30 cm")
    c.rate("slow", "range", 7, 12)
    c.meta("slow", "#param_set", "config change recorded in log")


RANGE = Plan(
    "bench_range", "range", "VL53L1X time-of-flight (I2C 0x29, XSHUT pin 32)",
    [
        ("prompt", "Hold a flat target (book, hand) about 30 cm in front of the sensor."),
        ("phase", "target", 10, "Keep the target at ~30 cm. distance_mm should read ~300."),
        ("cmd", "set range.budget_ms 100"), ("cmd", "set range.period_ms 100"), ("cmd", "restart range"),
        ("phase", "slow", 8, "Keep holding it. Now 100 ms per reading (10 Hz). Move it a bit if you like."),
        ("cmd", "set range.budget_ms 50"), ("cmd", "set range.period_ms 50"), ("cmd", "restart range"),
    ],
    range_checks, "VL53L1X on I2C (3.3 V, SDA 18, SCL 19), XSHUT on pin 32",
    setup=["VL53L1X VIN -> 3.3 V", *I2C_WIRING, "XSHUT -> Teensy pin 32",
           "Peel off the protective film over the sensor window"],
    plots=[("Distance (mm)", "range", ["distance_mm"]), ("Range status (0 = valid)", "range", ["status"])],
    troubleshoot=["status not 0: target too far/small, or the cover film is still on",
                  "'fault': XSHUT not on pin 32 (the sensor stays off)"],
)


# ---------------------------------------------------------------- PA1010D GPS
def gps_checks(c):
    stat = c.s.stream("gpsstat", "default")
    if stat:
        got = stat[-1]["bytes"] - stat[0]["bytes"]
        c.custom("default", "bytes arriving on pin 7 (RX2)", got > 0, got, "> 0",
                 "" if got else "nothing received: GPS TX -> Teensy pin 7, power, GND")
        errs = stat[-1]["checksum_errors"] - stat[0]["checksum_errors"]
        sent = stat[-1]["sentences"] - stat[0]["sentences"]
        c.custom("default", "valid NMEA sentences", sent > 0, sent, "> 0",
                 "" if sent or not got else "bytes but no sentences: wrong baud (see #gpsraw in session.log)")
        c.custom("default", "NMEA checksum error ratio", errs / max(sent, 1) < 0.02, errs / max(sent, 1), "< 0.02")
    c.health("default", "gps")
    c.rate("default", "gps", 4, 6)
    c.rate("rate_1hz", "gps", 0.7, 1.3)
    c.meta("rate_1hz", "#param_set", "config change recorded in log")
    fixes = [r for r in c.s.stream("gps", "default") if r["fix"] > 0]
    c.custom("default", "has a position fix (needs sky view)", True, len(fixes),
             "info only", "fix is not required to pass indoors")


GPS = Plan(
    "bench_gps", "gps", "Adafruit Mini GPS PA1010D (Serial2, pins 7/8)",
    [
        ("phase", "default", 15, "Nothing to do. 5 fixes/s expected (no sky view needed to pass)."),
        ("cmd", "set gps.rate_hz 1"), ("cmd", "restart gps"),
        ("phase", "rate_1hz", 12, "Nothing to do. GPS now set to 1 fix/s."),
        ("cmd", "set gps.rate_hz 5"), ("cmd", "restart gps"),
    ],
    gps_checks, "PA1010D: VIN 3.3 V, common GND, TX to Teensy 7, RX to Teensy 8",
    setup=["GPS VIN -> 3.3 V, GND -> GND",
           "GPS TX -> Teensy pin 7 (RX2)   <- crossed over: TX goes to RX",
           "GPS RX -> Teensy pin 8 (TX2)",
           "Near a window if you want a fix (not needed to pass)"],
    plots=[("Bytes / sentences received", "gpsstat", ["bytes", "sentences"]),
           ("Satellites, fix", "gps", ["sats", "fix"])],
    troubleshoot=["bytes = 0: TX/RX not crossed, no power, or no common GND. The GPS LED blinks once a second when powered",
                  "bytes > 0 but no sentences: wrong baud; look at the #gpsraw lines in session.log",
                  "rate fails but sentences arrive: the module ignored the rate command (PMTK220)"],
)


# ---------------------------------------------------------------- ELRS radio (MAVLink)
def radio_checks(c):
    c.health("link", "radio")
    c.count("link", "rc", 20)
    c.field("link", "rc", "ch1", "median", 900, 2100)
    rows = c.s.stream("radio", "link")
    c.custom("link", "radio statistics available", len(rows) >= 2, len(rows), ">= 2")
    if len(rows) >= 2:
        c.custom("link", "MAVLink messages received", rows[-1]["rx_msgs"] > rows[0]["rx_msgs"],
                 rows[-1]["rx_msgs"] - rows[0]["rx_msgs"], "> 0")
        c.custom("link", "telemetry queued to UART (not RF delivery)", rows[-1]["tx_msgs"] > rows[0]["tx_msgs"],
                 rows[-1]["tx_msgs"] - rows[0]["tx_msgs"], "> 0")
    if c.s.stream("rc", "sticks"):
        for ch in ("ch1", "ch2", "ch4"):
            c.field("sticks", "rc", ch, "span", 300, 1300, note="move all sticks to their ends")


RADIO = Plan(
    "bench_radio", "radio", "RadioMaster XR1 Nano, ELRS MAVLink mode (Serial1, pins 0/1, 460800)",
    [
        ("phase", "link", 10, "Leave the sticks centred. RC channels should sit near 1500."),
        ("prompt", "When you press Enter, move every stick to its ends a few times."),
        ("phase", "sticks", 10, "Move all sticks corner to corner. Each channel should swing ~1000-2000."),
    ],
    radio_checks, "XR1 Nano on Serial1 (5 V, pins 0/1) in MAVLink mode, transmitter on and bound",
    setup=["XR1 Nano 5 V -> 5 V, GND -> GND",
           "Receiver TX -> Teensy pin 0 (RX1), receiver RX -> Teensy pin 1 (TX1)",
           "Receiver set to MAVLink output, 460800 baud (ELRS web UI / Lua script)",
           "Transmitter on and bound: the receiver's LED is solid"],
    plots=[("RC sticks (us)", "rc", ["ch1", "ch2", "ch3", "ch4"]),
           ("Link (RSSI)", "radio", ["rssi", "remrssi"])],
    troubleshoot=["no rc lines: receiver not in MAVLink mode or wrong baud",
                  "TX counters only prove local queuing; use radio_link_check.py for ground-side replies"],
)


# ---------------------------------------------------------------- microSD
def sd_checks(c):
    tests = c.s.stream("sdtest")
    if tests:
        t = tests[-1]
        c.custom("selftest", "write/read/verify 1 MiB", t["ok"] == 1, t["ok"], "1")
        if t.get("bus") == "spi":
            # bit-banged SPI (Rust): a 512 MB SD2 card measured 167 / 450 kB/s on 2026-12-05
            c.custom("selftest", "write speed (kB/s)", t["write_kBps"] >= 100, t["write_kBps"], ">= 100")
            c.custom("selftest", "read speed (kB/s)", t["read_kBps"] >= 250, t["read_kBps"], ">= 250")
        else:
            # 4-bit SDIO at 24.75 MHz: should at least match the SPI numbers above
            # through the filesystem (one 512 B block per command), and the raw
            # 16-block reads should get well past 1 MB/s.
            c.custom("selftest", "bus", t.get("bus") == "sdio4", t.get("bus", "missing"), "sdio4")
            c.custom("selftest", "write speed (kB/s)", t["write_kBps"] >= 167, t["write_kBps"], ">= 167 (SPI)")
            c.custom("selftest", "read speed (kB/s)", t["read_kBps"] >= 450, t["read_kBps"], ">= 450 (SPI)")
            c.custom("selftest", "raw read speed (kB/s)", t.get("raw_read_kBps", 0) >= 1500,
                     t.get("raw_read_kBps", "missing"), ">= 1500")
    else:
        c.custom("selftest", "self test ran", False, "missing", "sdtest line")
    for phase in ("log_200", "log_2000"):
        c.health(phase, "sd")
        c.fraction(phase, "sd", lambda r: r["ok"] == 1, 1.0, "card ok while logging")
        c.field(phase, "sd", "errors", "max", 0, 0)
        c.field(phase, "sd", "max_write_us", "max", 0, 200000, note="worst single write/flush")
    c.field("log_200", "sd", "kbps", "median", 5, 50, key="kbps")
    # 2000 lines/s asks for ~100 kB/s. The GPIO SPI bus topped out at ~40 kB/s
    # with FAT updates on the 512 MB card; this phase measures the ceiling.
    c.field("log_2000", "sd", "kbps", "median", 25, 500, key="kbps", note="sustained ceiling")
    c.compare("log_200", "log_2000", "kbps", ">", 2.5, "more lines -> more throughput")


SD = Plan(
    "bench_sd", "sd", "Built-in microSD slot (4-bit SDIO, FAT16/FAT32)",
    [
        ("cmd", "sdtest"),  # after the schema exchange, so the result line is parsed
        ("phase", "selftest", 14, "Nothing to do: writing, reading back and checking a 1 MiB file (~10 s)."),
        ("phase", "log_200", 10, "Nothing to do: logging 200 lines/s."),
        ("cmd", "set sd.lines_s 2000"),
        ("phase", "log_2000", 10, "Nothing to do: logging 2000 lines/s."),
        ("cmd", "set sd.lines_s 200"),
    ],
    sd_checks, "FAT32 microSD card in the Teensy slot",
    setup=["microSD card formatted FAT32 or FAT16 (the Rust logger cannot read exFAT), pushed fully into the Teensy's slot",
           "Nothing else needs to be connected"],
    plots=[("Write throughput (kB/s)", "sd", ["kbps"]), ("Worst write (us)", "sd", ["max_write_us"])],
    troubleshoot=["self test fails: see the #sd_diag line (no reply = not seated; volume error = not FAT32)",
                  "no reply right after running the SPI firmware: unplug the Teensy once (the card stays in SPI mode until it loses power)",
                  "max_write_us very high: slow/old card; try a newer A1/U1 card"],
)

# The same plan on the old bit-banged SPI driver, for comparing against SDIO.
SD_SPI = Plan(**{**SD.__dict__, "env": "bench_sd_spi",
                 "summary": "Built-in microSD slot (old bit-banged SPI driver, for comparison)"})


# ---------------------------------------------------------------- servo outputs
def pwm_checks(c):
    hold = c.s.stream("pwm", "hold_1500")
    c.custom("hold_1500", "all 12 channels at 1500 us",
             bool(hold) and all(all(r[f"ch{i}"] == 1500 for i in range(1, 13)) for r in hold[2:]),
             len(hold), "every sample")
    loop = [r for r in hold if r["loop_count"] > 0]
    if loop:
        c.field("hold_1500", "pwm", "loop_us", "median", 1490, 1510, note="measured on the loopback pin")
    c.field("sweep", "pwm", "ch1", "span", 800, 1000, note="1000..2000 us sweep")
    off = c.s.stream("pwm", "disarmed")
    c.custom("disarmed", "outputs off after disarm",
             bool(off) and all(r["armed"] == 0 and r["ch1"] == 0 for r in off[2:]), len(off), "all zero")


PWM = Plan(
    "bench_pwm", "pwm", "12 servo/ESC outputs",
    [
        ("prompt", "REMOVE ALL PROPELLERS. Servo on channel 1 (pin 2) if you have one."),
        ("cmd", "arm"), ("cmd", "pwm all 1500"),
        ("phase", "hold_1500", 5, "All outputs at 1500 us: a servo on ch1 should sit centred."),
        ("cmd", "sweep all"),
        ("phase", "sweep", 8, "Sweeping 1000-2000 us: a servo on ch1 should swing end to end."),
        ("cmd", "disarm"),
        ("phase", "disarmed", 3, "Disarmed: outputs off, the servo goes limp."),
    ],
    pwm_checks, "a scope or one servo, props off",
    setup=["PROPELLERS OFF",
           "Servo signal -> Teensy pin 2 (channel 1), servo + -> 5 V BEC, servo - -> GND (common GND with Teensy)",
           "No servo or ESC has been tried on these outputs yet: start with a scope, then one servo",
           "Channels 1-12 = pins 2 3 4 5 6 15 22 23 28 29 36 37"],
    plots=[("Commanded pulse (us)", "pwm", ["ch1", "ch2", "ch3"])],
    troubleshoot=["servo doesn't move but checks pass: servo power/GND (needs a BEC, not the Teensy's 3.3 V)"],
    needs_person=True,
)


# ---------------------------------------------------------------- whole system (flight firmware)
def system_checks(c):
    for dev in ("imu", "baro", "airspeed", "range", "gps"):
        c.health("run", dev)
    c.rate("run", "imu", 80, 120)
    c.rate("run", "baro", 40, 150)
    c.rate("run", "airspeed", 35, 60)
    c.rate("run", "gps", 4, 6)
    c.rate("run", "range", 15, 25)
    c.rate("run", "est", 15, 25, device="none")
    reported = [line.split(",")[-1] for _, line in c.s.meta if line.startswith("#state,")]
    c.custom("end", "state machine reached 'disarmed' (sensors ready)", "disarmed" in reported,
             ",".join(reported) or "none", "disarmed")
    c.field("run", "pwm", "ch3", "min", 1000, 1000, note="motor off")
    c.field("run", "pwm", "ch3", "max", 1000, 1000, note="motor off")
    c.field("run", "ctrl", "armed", "max", 0, 0, note="must stay disarmed")
    c.field("run", "pwm", "ch1", "min", 1500, 1500, note="disarmed surface centred")
    c.field("run", "pwm", "ch1", "max", 1500, 1500, note="disarmed surface centred")
    c.meta("setup", "#hello,flight", "flight firmware identified")


SYSTEM = Plan(
    "flight", "system", "Integrated flight firmware, all peripherals",
    [
        ("phase", "run", 20, "Hands off. All sensors should be 'ok' at their rates."),
        ("cmd", "status"), ("cmd", "state"),
        ("phase", "end", 2, "Done."),
    ],
    system_checks, "everything connected; props off",
    setup=["Every peripheral wired as in its own bench test", "PROPELLERS OFF; board flat and still; don't touch the arm switch"],
    plots=[("Attitude estimate", "est", ["roll_deg", "pitch_deg"]),
           ("Altitude / airspeed", "est", ["alt_m", "airspeed_mps"]),
           ("Throttle / ch1 (us)", "pwm", ["ch1", "ch3"])],
)


PLANS = {"baro": BARO, "imu": IMU, "airspeed": AIRSPEED, "range": RANGE, "gps": GPS,
         "radio": RADIO, "sd": SD, "sd_spi": SD_SPI, "pwm": PWM, "system": SYSTEM}
