"""Radio lab logic without any GUI: the keyboard "RadioMaster Pocket" and the
parsing of what the test bench firmware reports. test_bench.py draws it.

Channel map (AETR, same as the Rust autopilot's defaults):
    1 roll   2 pitch   3 throttle   4 yaw      (Mode 2: throttle + yaw on the left stick)
    5 SA (2-pos)   6 SB (3-pos: picks the controller, up MANUAL, mid/down STABILIZE)
    7 SC (3-pos)   8 SD (2-pos)
    9 SE (momentary)   10 S1 (pot)   11, 12 unused (sent at 988 us)
"""
from __future__ import annotations

import math
import time
from collections import defaultdict, deque
from dataclasses import dataclass, field

US_MIN, US_MID, US_MAX = 988, 1500, 2012
CHANNELS = 12
CHANNEL_NAMES = ["Roll", "Pitch", "Throttle", "Yaw", "SA", "SB", "SC", "SD", "SE", "S1 pot", "Ch 11", "Ch 12"]

SPRING_OUT = 4.0    # stick travel per second while a key is held (0 -> full in 0.25 s)
SPRING_BACK = 6.0   # self-centring speed after release
THROTTLE_RATE = 0.8  # throttle travel per second while W/S is held (non-centring)
POT_RATE = 0.8


def stick_us(v: float) -> int:
    """-1..1 -> 988..2012 us."""
    return int(round(US_MID + max(-1.0, min(1.0, v)) * (US_MAX - US_MID)))


def throttle_us(v: float) -> int:
    """0..1 -> 988..2012 us."""
    return int(round(US_MIN + max(0.0, min(1.0, v)) * (US_MAX - US_MIN)))


def us_to_stick(us: float) -> float:
    return max(-1.0, min(1.0, (us - US_MID) / (US_MAX - US_MID)))


def us_to_throttle(us: float) -> float:
    return max(0.0, min(1.0, (us - US_MIN) / (US_MAX - US_MIN)))


@dataclass
class Switch:
    name: str
    positions: int          # 2 or 3; 0 = momentary
    channel: int            # 1-based
    pos: int = 0            # 0 = up/away (988 us) ... positions-1 = down/towards you (2012 us)

    def us(self) -> int:
        if self.positions <= 2:
            return US_MAX if self.pos else US_MIN
        return (US_MIN, US_MID, US_MAX)[self.pos]

    def flip(self) -> None:
        if self.positions == 3:
            self.pos = (self.pos + 1) % 3
        else:
            self.pos = 0 if self.pos else 1

    def label(self) -> str:
        if self.positions == 0:
            return "HELD" if self.pos else "off"
        if self.positions == 2:
            return "ON" if self.pos else "off"
        return ("up", "mid", "down")[self.pos]


class Handset:
    """Sticks + switches driven by keys. Call key_down/key_up, then tick(dt)."""

    def __init__(self):
        self.roll = self.pitch = self.yaw = 0.0
        self.throttle = 0.0
        self.pot = 0.0
        self.held: set[str] = set()
        self.precision = False
        self.switches = {
            "SA": Switch("SA", 2, 5), "SB": Switch("SB", 3, 6), "SC": Switch("SC", 3, 7),
            "SD": Switch("SD", 2, 8), "SE": Switch("SE", 0, 9),
        }
        self.mouse_left: tuple[float, float] | None = None   # (yaw, throttle) while dragging
        self.mouse_right: tuple[float, float] | None = None  # (roll, pitch) while dragging

    # keys are Tk keysyms, lower-cased
    def key_down(self, key: str) -> str | None:
        """Returns the switch name that changed, if any."""
        if key in ("shift_l", "shift_r"):
            self.precision = True
        if key in self.held:
            return None  # auto-repeat
        self.held.add(key)
        flips = {"1": "SA", "2": "SB", "3": "SC", "4": "SD"}
        if key in flips:
            self.switches[flips[key]].flip()
            return flips[key]
        if key == "space":
            self.switches["SE"].pos = 1
            return "SE"
        if key == "escape":  # reset: throttle to zero, every switch off
            self.throttle = 0.0
            for sw in self.switches.values():
                sw.pos = 0
            return "SA"
        return None

    def key_up(self, key: str) -> str | None:
        if key in ("shift_l", "shift_r"):
            self.precision = False
        self.held.discard(key)
        if key == "space":
            self.switches["SE"].pos = 0
            return "SE"
        return None

    def release_all(self) -> None:
        """Window lost focus: let go of everything (sticks spring back, SE released)."""
        self.held.clear()
        self.precision = False
        self.switches["SE"].pos = 0

    @staticmethod
    def _spring(value: float, target: float, dt: float) -> float:
        rate = SPRING_OUT if target != 0 else SPRING_BACK
        if value < target:
            return min(target, value + rate * dt)
        return max(target, value - rate * dt)

    def tick(self, dt: float) -> None:
        h = self.held
        limit = 0.5 if self.precision else 1.0
        if self.mouse_right is None:
            self.roll = self._spring(self.roll, limit * ((("right" in h) - ("left" in h))), dt)
            self.pitch = self._spring(self.pitch, limit * ((("up" in h) - ("down" in h))), dt)
        else:
            self.roll, self.pitch = self.mouse_right
        if self.mouse_left is None:
            self.yaw = self._spring(self.yaw, limit * ((("d" in h) - ("a" in h))), dt)
            rate = THROTTLE_RATE * (0.4 if self.precision else 1.0)
            self.throttle = max(0.0, min(1.0, self.throttle + rate * dt * (("w" in h) - ("s" in h))))
        else:
            self.yaw, self.throttle = self.mouse_left
        self.pot = max(0.0, min(1.0, self.pot + POT_RATE * dt * (("bracketright" in h) - ("bracketleft" in h))))

    def channels(self) -> list[int]:
        ch = [US_MIN] * CHANNELS
        ch[0] = stick_us(self.roll)
        ch[1] = stick_us(self.pitch)
        ch[2] = throttle_us(self.throttle)
        ch[3] = stick_us(self.yaw)
        for s in self.switches.values():
            ch[s.channel - 1] = s.us()
        ch[9] = throttle_us(self.pot)
        return ch

    def rc_line(self) -> str:
        return "rc " + " ".join(str(v) for v in self.channels())


# ---------------------------------------------------------------- firmware reports
LINK_FIELDS = ["rx_age_ms", "up_lq", "up_rssi1", "up_rssi2", "up_snr", "rf_mode", "tx_power",
               "tx_age_ms", "down_lq", "down_rssi", "down_snr", "rc_sent", "rc_received",
               "bytes_a", "bytes_b", "bad_crc_a", "bad_crc_b", "tx_on", "failsafe"]


@dataclass
class Message:
    direction: str      # "up" (to receiver), "down" (to transmitter), "ping"
    seq: int
    text: str
    sent_at: float
    arrived_ms: int | None = None
    reply: str | None = None
    reply_ms: int | None = None


@dataclass
class LabState:
    hello: str = ""
    rx_age_ms: int = -1
    rx_us: list[int] = field(default_factory=lambda: [0] * CHANNELS)
    rx_at: float = 0.0
    link: dict = field(default_factory=dict)
    link_at: float = 0.0
    flight_mode: str = ""
    flight_mode_at: float = 0.0
    fc_state: str = ""
    failsafe: bool = True
    tx_on: bool = True
    last_ping: tuple[int, int, int] | None = None  # up, down, rtt (ms)
    messages: dict = field(default_factory=dict)   # (direction, seq) -> Message
    events: list = field(default_factory=list)     # human-readable lines for the log panel

    def handle(self, line: str, now: float | None = None) -> None:
        now = time.monotonic() if now is None else now
        if not line.startswith("#"):
            return
        head, _, rest = line.partition(",")
        if head == "#rx":
            parts = rest.split(",")
            try:
                self.rx_age_ms = int(parts[0])
                self.rx_us = [int(v) for v in parts[1:1 + CHANNELS]] + [0] * max(0, CHANNELS - len(parts) + 1)
                self.rx_at = now
            except ValueError:
                pass
        elif head == "#link":
            vals = rest.split(",")
            try:
                self.link = dict(zip(LINK_FIELDS, (int(v) for v in vals)))
                self.link_at = now
                self.tx_on = bool(self.link.get("tx_on", 1))
                self.failsafe = bool(self.link.get("failsafe", 0))
            except ValueError:
                pass
        elif head == "#hello":
            self.hello = rest
        elif head == "#fm":
            if rest != self.flight_mode:
                self.events.append(f"handset screen now shows: {rest}")
            self.flight_mode, self.flight_mode_at = rest, now
        elif head == "#fc":
            self.fc_state = rest
        elif head == "#failsafe":
            self.failsafe = rest.strip() == "1"
            self.events.append("PC sticks stopped: Teensy sends SAFE values (throttle low, switches off)"
                               if self.failsafe else "Teensy is sending your sticks again")
        elif head == "#tx":
            self.tx_on = rest.strip() == "1"
            self.events.append("RC output to XR1 A " + ("ON" if self.tx_on else "OFF (link will drop)"))
        elif head == "#sent":
            kind, _, tail = rest.partition(",")
            seq_s, _, text = tail.partition(",")
            if seq_s.isdigit():
                direction = "ping" if kind == "ping" else kind
                self.messages[(direction, int(seq_s))] = Message(direction, int(seq_s), text or "ping", now)
        elif head == "#msg":
            kind, seq_s, ms_s, text = (rest.split(",", 3) + ["", "", ""])[:4]
            if not (seq_s.isdigit() and ms_s.lstrip("-").isdigit()):
                return
            seq, ms = int(seq_s), int(ms_s)
            if kind == "up":
                m = self.messages.get(("up", seq))
                if m:
                    m.arrived_ms = ms
                self.events.append(f"receiver got #{seq} '{text}' after {ms} ms")
            elif kind == "reply":
                m = self.messages.get(("up", seq))
                if m:
                    m.reply, m.reply_ms = text, ms
                self.events.append(f"transmitter got reply to #{seq}: '{text}' ({ms} ms down)")
            elif kind == "down":
                m = self.messages.get(("down", seq))
                if m:
                    m.arrived_ms = ms
                self.events.append(f"transmitter got #{seq} '{text}' after {ms} ms")
        elif head == "#ping":
            parts = rest.split(",")
            if len(parts) >= 4 and all(p.isdigit() for p in parts[:4]):
                seq, up, down, rtt = (int(p) for p in parts[:4])
                self.last_ping = (up, down, rtt)
                m = self.messages.get(("ping", seq))
                if m:
                    m.arrived_ms, m.reply_ms = up, down
                self.events.append(f"ping #{seq}: up {up} ms + down {down} ms = {rtt} ms round trip")
        elif head in ("#warn", "#error"):
            self.events.append(line)

    def pending(self, now: float | None = None, after_s: float = 8.0) -> list[Message]:
        now = time.monotonic() if now is None else now
        return [m for m in self.messages.values() if m.arrived_ms is None and now - m.sent_at > after_s]


# ---------------------------------------------------------------- sensor streams
def euler_deg(w, x, y, z):
    """Roll/pitch/yaw in degrees from a unit quaternion (aerospace ZYX order)."""
    roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))))
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return {"roll_deg": roll, "pitch_deg": pitch, "yaw_deg": yaw}


class SensorModel:
    """Schema-driven data lines ("#schema,imu,t_ms,qw,..." then "imu,123,...") and
    health lines, as printed by the C++ console (same protocol as the dashboard)."""

    def __init__(self):
        self.schemas: dict[str, list[str]] = {}
        self.latest: dict[str, tuple[float, dict]] = {}
        self.history = defaultdict(lambda: deque(maxlen=4000))  # 40 s of the 100 Hz IMU
        self.health: dict[str, tuple[float, dict]] = {}
        self.unknown: set[str] = set()  # data streams seen before their #schema line

    def feed(self, line: str, now: float | None = None) -> bool:
        now = time.monotonic() if now is None else now
        p = line.strip().split(",")
        if p[0] == "#schema" and len(p) > 3:
            self.schemas[p[1]] = p[2:]
            self.unknown.discard(p[1])
            return False
        if p[0] not in self.schemas:
            if p[0] and p[0][0].isalpha() and p[0].replace("_", "").isalnum() and len(p) > 2:
                self.unknown.add(p[0])  # data without a field list: ask the board for "schema"
            return False
        fields = self.schemas[p[0]]
        if len(fields) != len(p) - 1:
            return False
        values = {}
        for key, raw in zip(fields, p[1:]):
            try:
                v = float(raw)
                values[key] = v if math.isfinite(v) else raw
            except ValueError:
                values[key] = raw
        if p[0] == "imu" and all(isinstance(values.get(k), float) for k in ("qw", "qx", "qy", "qz")):
            values = {**euler_deg(values["qw"], values["qx"], values["qy"], values["qz"]), **values}
        if p[0] == "health":
            self.health[str(values.get("device"))] = (now, values)
        else:
            self.latest[p[0]] = (now, values)
            self.history[p[0]].append((now, values))
        return True
