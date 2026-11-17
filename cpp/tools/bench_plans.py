"""What `bench.py run <device>` does for each peripheral.

Each plan is a list of steps followed by checks. Steps:
    ("phase", name, seconds)   record data, tagged with `name`
    ("cmd", "set baro.osr 256")  send a console command (recorded in the log)
    ("prompt", text)           ask the operator to do something (skipped with --auto)
Checks receive a benchlib.Checker and compare each phase against limits.

Limits are deliberately loose: they prove the device talks, produces plausible
data at the configured rate, and reacts to config changes. Tighten them once you
have real numbers from your hardware (the reports show the measured values).
"""
from dataclasses import dataclass
from typing import Callable


@dataclass
class Plan:
    env: str           # PlatformIO environment to upload
    device: str        # device name in health lines
    summary: str
    steps: list
    checks: Callable
    needs: str = ""    # what must be connected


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
    if any(p == "lift" for p, _ in c.s.meta) or c.s.stream("baro", "lift"):
        c.field("lift", "baro", "pressure_pa", "span", 5, 5000, note="raise/lower the board ~1 m")


BARO = Plan("bench_baro", "baro", "MS5611 barometer (I2C 0x77)", [
    ("phase", "default", 10),
    ("cmd", "set baro.osr 256"), ("cmd", "restart baro"),
    ("phase", "osr_256", 8),
    ("cmd", "set baro.osr 4096"), ("cmd", "restart baro"),
    ("prompt", "Slowly raise the board ~1 m and lower it again during the next 10 s."),
    ("phase", "lift", 10),
], baro_checks, "GY-63 on J6 (3.3 V, SDA 18, SCL 19)")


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
    c.rate("rate_50", "imu", 40, 60)
    c.meta("rate_50", "#param_set", "config change recorded in log")
    if c.s.stream("imu", "rotate"):
        c.field("rotate", "imu", "gz_rps", "span", 0.5, 100, note="turn the board about its vertical axis")


IMU = Plan("bench_imu", "imu", "BNO085 AHRS (I2C 0x4A)", [
    ("prompt", "Put the board flat and keep it still."),
    ("phase", "still", 10),
    ("cmd", "set imu.rate_hz 50"), ("cmd", "restart imu"),
    ("phase", "rate_50", 6),
    ("cmd", "set imu.rate_hz 100"), ("cmd", "restart imu"),
    ("prompt", "Rotate the board back and forth about its vertical axis for the next 8 s."),
    ("phase", "rotate", 8),
], imu_checks, "BNO085 on J5 (3.3 V, I2C)")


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


AIRSPEED = Plan("bench_airspeed", "airspeed", "MS4525DO differential pressure (I2C 0x28)", [
    ("prompt", "Cover the pitot from wind. The first second after start is the zero calibration."),
    ("phase", "rest", 10),
    ("cmd", "set air.period_ms 50"), ("cmd", "restart airspeed"),
    ("phase", "slow", 6),
    ("cmd", "set air.period_ms 20"), ("cmd", "restart airspeed"),
    ("prompt", "Blow gently into the pitot (total pressure port) a few times over the next 8 s."),
    ("phase", "blow", 8),
], air_checks, "MS4525DO on J7 (3.3 V rail, I2C)")


# ---------------------------------------------------------------- VL53L1X rangefinder
def range_checks(c):
    c.health("target", "range")
    c.rate("target", "range", 15, 25)
    c.fraction("target", "range", lambda r: r["status"] == 0, 0.8, "valid readings")
    c.field("target", "range", "distance_mm", "median", 150, 600, note="target held at ~30 cm")
    c.rate("slow", "range", 7, 12)
    c.meta("slow", "#param_set", "config change recorded in log")


RANGE = Plan("bench_range", "range", "VL53L1X time-of-flight (I2C 0x29, XSHUT pin 32)", [
    ("prompt", "Hold a flat target (hand, book) about 30 cm in front of the sensor for 10 s."),
    ("phase", "target", 10),
    ("cmd", "set range.budget_ms 100"), ("cmd", "set range.period_ms 100"), ("cmd", "restart range"),
    ("phase", "slow", 8),
    ("cmd", "set range.budget_ms 50"), ("cmd", "set range.period_ms 50"), ("cmd", "restart range"),
], range_checks, "VL53L1X on J8 (I2C + XSHUT on pin 32)")


# ---------------------------------------------------------------- PA1010D GPS
def gps_checks(c):
    c.health("default", "gps")
    c.rate("default", "gps", 4, 6)
    stat = c.s.stream("gpsstat", "default")
    if stat:
        errs = stat[-1]["checksum_errors"] - stat[0]["checksum_errors"]
        sent = max(stat[-1]["sentences"] - stat[0]["sentences"], 1)
        c.custom("default", "NMEA checksum error ratio", errs / sent < 0.02, errs / sent, "< 0.02")
    c.rate("rate_1hz", "gps", 0.7, 1.3)
    c.meta("rate_1hz", "#param_set", "config change recorded in log")
    fixes = [r for r in c.s.stream("gps", "default") if r["fix"] > 0]
    c.custom("default", "has a position fix (needs sky view)", True, len(fixes),
             "info only", "fix is not required to pass indoors")


GPS = Plan("bench_gps", "gps", "Adafruit Mini GPS PA1010D (Serial1, pins 0/1)", [
    ("phase", "default", 15),
    ("cmd", "set gps.rate_hz 1"), ("cmd", "restart gps"),
    ("phase", "rate_1hz", 12),
    ("cmd", "set gps.rate_hz 5"), ("cmd", "restart gps"),
], gps_checks, "Mini GPS on J4 (5 V, UART)")


# ---------------------------------------------------------------- ELRS radio (MAVLink)
def radio_checks(c):
    c.health("link", "radio")
    c.count("link", "rc", 20)
    c.field("link", "rc", "ch1", "median", 900, 2100)
    rows = c.s.stream("radio", "link")
    if len(rows) >= 2:
        c.custom("link", "MAVLink messages received", rows[-1]["rx_msgs"] > rows[0]["rx_msgs"],
                 rows[-1]["rx_msgs"] - rows[0]["rx_msgs"], "> 0")
        c.custom("link", "telemetry sent", rows[-1]["tx_msgs"] > rows[0]["tx_msgs"],
                 rows[-1]["tx_msgs"] - rows[0]["tx_msgs"], "> 0")
    if c.s.stream("rc", "sticks"):
        for ch in ("ch1", "ch2", "ch4"):
            c.field("sticks", "rc", ch, "span", 300, 1300, note="move all sticks to their ends")


RADIO = Plan("bench_radio", "radio", "RadioMaster XR1 Nano, ELRS MAVLink mode (Serial2, pins 7/8, 460800)", [
    ("phase", "link", 10),
    ("prompt", "Move every stick to its ends a few times in the next 10 s."),
    ("phase", "sticks", 10),
], radio_checks, "XR1 Nano on J3, transmitter on and bound, receiver in MAVLink mode")


# ---------------------------------------------------------------- microSD
def sd_checks(c):
    tests = c.s.stream("sdtest")
    if tests:
        t = tests[-1]
        c.custom("selftest", "write/read/verify 1 MiB", t["ok"] == 1, t["ok"], "1")
        c.custom("selftest", "write speed (kB/s)", t["write_kBps"] >= 200, t["write_kBps"], ">= 200")
        c.custom("selftest", "read speed (kB/s)", t["read_kBps"] >= 500, t["read_kBps"], ">= 500")
    else:
        c.custom("selftest", "self test ran", False, "missing", "sdtest line")
    for phase in ("log_200", "log_2000"):
        c.health(phase, "sd")
        c.fraction(phase, "sd", lambda r: r["ok"] == 1, 1.0, "card ok while logging")
        c.field(phase, "sd", "errors", "max", 0, 0)
        c.field(phase, "sd", "max_write_us", "max", 0, 200000, note="worst single write/flush")
    c.field("log_200", "sd", "kbps", "median", 5, 50, key="kbps")
    c.field("log_2000", "sd", "kbps", "median", 50, 500, key="kbps")
    c.compare("log_200", "log_2000", "kbps", ">", 5, "10x more lines -> more throughput")


SD = Plan("bench_sd", "sd", "Built-in microSD slot (SDIO)", [
    ("phase", "selftest", 6),
    ("phase", "log_200", 10),
    ("cmd", "set sd.lines_s 2000"),
    ("phase", "log_2000", 10),
    ("cmd", "set sd.lines_s 200"),
], sd_checks, "FAT32 microSD card in the Teensy slot")


# ---------------------------------------------------------------- servo outputs
def pwm_checks(c):
    hold = c.s.stream("pwm", "hold_1500")
    c.custom("hold_1500", "all 12 channels at 1500 us",
             bool(hold) and all(all(r[f"ch{i}"] == 1500 for i in range(1, 13)) for r in hold[2:]),
             len(hold), "every sample")
    loop = [r for r in hold if r["loop_count"] > 0]
    if loop:
        c.field("hold_1500", "pwm", "loop_us", "median", 1490, 1510, note="measured on the loopback pin")
    sweep = c.s.stream("pwm", "sweep")
    c.field("sweep", "pwm", "ch1", "span", 800, 1000, note="1000..2000 us sweep")
    off = c.s.stream("pwm", "disarmed")
    c.custom("disarmed", "outputs off after disarm",
             bool(off) and all(r["armed"] == 0 and r["ch1"] == 0 for r in off[2:]), len(off), "all zero")


PWM = Plan("bench_pwm", "pwm", "12 servo/ESC outputs on J10", [
    ("prompt", "REMOVE PROPELLERS. Optional: jumper channel 1 (pin 2) to pin 33 for a measured check."),
    ("cmd", "set pwm.loop_pin 33"), ("cmd", "restart pwm"),
    ("cmd", "arm"), ("cmd", "pwm all 1500"),
    ("phase", "hold_1500", 5),
    ("cmd", "sweep all"),
    ("phase", "sweep", 8),
    ("cmd", "disarm"),
    ("phase", "disarmed", 3),
], pwm_checks, "servo/ESC on J10, or a scope / loopback jumper")


# ---------------------------------------------------------------- whole system (flight firmware)
def system_checks(c):
    for dev in ("imu", "baro", "airspeed"):
        c.health("run", dev)
    c.rate("run", "imu", 80, 120)
    c.rate("run", "baro", 40, 150)
    c.rate("run", "airspeed", 35, 60)
    c.rate("run", "est", 15, 25)
    reported = [line.split(",")[-1] for _, line in c.s.meta if line.startswith("#state,")]
    c.custom("end", "state machine reached 'disarmed' (sensors ready)", "disarmed" in reported,
             ",".join(reported) or "none", "disarmed")
    c.field("run", "pwm", "ch3", "max", 900, 1100, note="throttle stays at its disarmed value")
    c.meta("setup", "#hello,flight", "flight firmware identified")


SYSTEM = Plan("flight", "system", "Integrated flight firmware, all peripherals", [
    ("phase", "run", 20),
    ("cmd", "status"), ("cmd", "tasks"), ("cmd", "state"),
    ("phase", "end", 2),
], system_checks, "everything connected; props off")


PLANS = {"baro": BARO, "imu": IMU, "airspeed": AIRSPEED, "range": RANGE, "gps": GPS,
         "radio": RADIO, "sd": SD, "pwm": PWM, "system": SYSTEM}
