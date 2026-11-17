"""Shared pieces of the bench tool: serial capture, log parsing and checks.

The firmware (C++ or Rust branch, same format) prints:
    #hello,<firmware>,<lang>,<version>        identity
    #schema,<stream>,t_ms,<field>,...         column names for a stream
    <stream>,<t_ms>,<value>,...               data
    health,<t_ms>,<device>,<state>,<ok>,<errors>,<rate_hz>
    #cmd / #param_set / #ok / #error / ...    console traffic
"""
from __future__ import annotations

import csv
import math
import statistics
import time
from dataclasses import dataclass, field
from pathlib import Path

PJRC_VID = 0x16C0


# ---------------------------------------------------------------- serial
def find_port(preferred: str | None = None, timeout_s: float = 20.0) -> str:
    """Wait for a Teensy USB serial port to appear and return its name."""
    from serial.tools import list_ports  # pyserial

    if preferred:
        return preferred
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        ports = [p for p in list_ports.comports() if p.vid == PJRC_VID]
        if ports:
            return ports[0].device
        time.sleep(0.25)
    raise SystemExit("No Teensy serial port found. Plug in the board or pass --port.")


def read_session_log(path: Path):
    """Lines of a saved session.log as (time, phase, line), honouring @phase markers."""
    phase, out = "setup", []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith("@phase "):
            phase = line[7:]
        elif not line.startswith("> "):
            out.append((0.0, phase, line))
    return out


class Link:
    """Line-oriented serial connection that tags every line with the current phase."""

    def __init__(self, port: str, raw_log: Path):
        import serial  # pyserial

        self.ser = serial.Serial(port, 115200, timeout=0.05)
        try:
            self.ser.dtr = True  # Teensy USB serial only sends when DTR is set
        except OSError:
            pass  # pseudo-terminals (simulator) have no DTR
        self.raw = raw_log.open("w", encoding="utf-8", newline="\n")
        self.pending = b""
        self.lines: list[tuple[float, str, str]] = []  # (host time, phase, line)
        self._phase = "setup"

    @property
    def phase(self):
        return self._phase

    @phase.setter
    def phase(self, name):
        # Phase markers are stored in session.log so a saved session can be re-checked.
        self._phase = name
        self.raw.write(f"@phase {name}\n")

    def close(self):
        self.ser.close()
        self.raw.close()

    def send(self, command: str):
        self.raw.write(f"> {command}\n")
        self.ser.write((command + "\n").encode())
        self.ser.flush()

    def pump(self, seconds: float, echo=None):
        end = time.time() + seconds
        while time.time() < end:
            chunk = self.ser.read(4096)
            if not chunk:
                continue
            self.pending += chunk
            *complete, self.pending = self.pending.split(b"\n")
            for raw in complete:
                line = raw.decode("utf-8", "replace").rstrip("\r")
                if not line:
                    continue
                self.lines.append((time.time(), self.phase, line))
                self.raw.write(line + "\n")
                if echo:
                    echo(line)

    def command(self, command: str, settle_s: float = 0.5, echo=None):
        self.send(command)
        self.pump(settle_s, echo)


# ---------------------------------------------------------------- parsing
@dataclass
class Session:
    hello: list[str] = field(default_factory=list)
    schemas: dict[str, list[str]] = field(default_factory=dict)
    rows: dict[str, list[tuple[str, dict]]] = field(default_factory=dict)  # stream -> [(phase, row)]
    meta: list[tuple[str, str]] = field(default_factory=list)              # (phase, '#...' line)

    @classmethod
    def parse(cls, lines):
        s = cls()
        for _, phase, line in lines:
            if line.startswith("#"):
                parts = line[1:].split(",")
                if parts[0] == "hello":
                    s.hello = parts[1:]
                elif parts[0] == "schema" and len(parts) > 2:
                    s.schemas[parts[1]] = parts[2:]
                s.meta.append((phase, line))
                continue
            parts = line.split(",")
            names = s.schemas.get(parts[0])
            if not names or len(parts) - 1 != len(names):
                continue  # unknown stream or truncated line
            row = {}
            for name, value in zip(names, parts[1:]):
                try:
                    row[name] = float(value)
                except ValueError:
                    row[name] = value
            s.rows.setdefault(parts[0], []).append((phase, row))
        return s

    def stream(self, name, phase=None, device=None):
        out = [r for p, r in self.rows.get(name, []) if phase is None or p == phase]
        if device is not None:
            out = [r for r in out if r.get("device") == device]
        return out

    def write_csvs(self, folder: Path):
        for name, rows in self.rows.items():
            cols = ["phase"] + self.schemas[name]
            with (folder / f"{name}.csv").open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow(cols)
                for phase, row in rows:
                    w.writerow([phase] + [row.get(c, "") for c in cols[1:]])


# ---------------------------------------------------------------- checks
@dataclass
class Result:
    phase: str
    name: str
    passed: bool
    value: str
    limit: str
    note: str = ""


def _fmt(v):
    if isinstance(v, float):
        return f"{v:.4g}"
    return str(v)


def stats_of(rows, fieldname):
    vals = [r[fieldname] for r in rows if isinstance(r.get(fieldname), float) and math.isfinite(r[fieldname])]
    if not vals:
        return None
    return {
        "n": len(vals), "min": min(vals), "max": max(vals), "mean": statistics.fmean(vals),
        "median": statistics.median(vals), "std": statistics.pstdev(vals) if len(vals) > 1 else 0.0,
        "span": max(vals) - min(vals),
    }


def sample_rate(rows):
    """Samples per second from the device timestamps (t_ms)."""
    t = [r["t_ms"] for r in rows if isinstance(r.get("t_ms"), float)]
    if len(t) < 3 or t[-1] <= t[0]:
        return 0.0
    return (len(t) - 1) / ((t[-1] - t[0]) / 1000.0)


class Checker:
    """Evaluates checks against one parsed session and collects results."""

    def __init__(self, session: Session):
        self.s = session
        self.results: list[Result] = []
        self.metrics: dict[tuple[str, str], float] = {}  # (phase, metric name) -> value, for comparisons

    def _add(self, phase, name, passed, value, limit, note=""):
        self.results.append(Result(phase, name, bool(passed), _fmt(value), limit, note))

    def rate(self, phase, stream, lo, hi, key=None):
        r = sample_rate(self.s.stream(stream, phase))
        self.metrics[(phase, key or f"{stream}.rate")] = r
        self._add(phase, f"{stream} sample rate (Hz)", lo <= r <= hi, r, f"{lo}..{hi}")

    def count(self, phase, stream, minimum):
        n = len(self.s.stream(stream, phase))
        self._add(phase, f"{stream} samples", n >= minimum, n, f">= {minimum}")

    def field(self, phase, stream, fieldname, stat, lo, hi, key=None, note=""):
        st = stats_of(self.s.stream(stream, phase), fieldname)
        v = st[stat] if st else float("nan")
        if key:
            self.metrics[(phase, key)] = v
        ok = st is not None and lo <= v <= hi
        self._add(phase, f"{stream}.{fieldname} {stat}", ok, v, f"{lo}..{hi}", note)

    def fraction(self, phase, stream, predicate, lo, label):
        rows = self.s.stream(stream, phase)
        f = (sum(1 for r in rows if predicate(r)) / len(rows)) if rows else 0.0
        self._add(phase, label, f >= lo, f, f">= {lo}")

    def health(self, phase, device, max_errors_per_s=0.5, require_ok=True):
        rows = self.s.stream("health", phase, device=device)
        if not rows:
            self._add(phase, f"{device} health reported", False, "none", "health lines")
            return
        last = rows[-1]
        if require_ok:
            self._add(phase, f"{device} state at end", last["state"] == "ok", last["state"], "ok")
        errs = last["errors"] - rows[0]["errors"]
        secs = max((last["t_ms"] - rows[0]["t_ms"]) / 1000.0, 1.0)
        self._add(phase, f"{device} errors per second", errs / secs <= max_errors_per_s, errs / secs,
                  f"<= {max_errors_per_s}")

    def meta(self, phase, prefix, label):
        found = any(p == phase and line.startswith(prefix) for p, line in self.s.meta)
        self._add(phase, label, found, "seen" if found else "missing", prefix)

    def no_errors(self, phase):
        errs = [line for p, line in self.s.meta if p == phase and line.startswith("#error")]
        self._add(phase, "console errors", not errs, len(errs), "0", "; ".join(errs[:3]))

    def compare(self, a, b, metric, relation, factor, label):
        va, vb = self.metrics.get((a, metric)), self.metrics.get((b, metric))
        if va is None or vb is None or math.isnan(va) or math.isnan(vb):
            self._add(b, label, False, "n/a", "")
            return
        ok = vb >= va * factor if relation == ">" else vb <= va * factor
        self._add(b, label, ok, f"{_fmt(va)} -> {_fmt(vb)}", f"{relation} {factor}x")

    def custom(self, phase, label, passed, value, limit, note=""):
        self._add(phase, label, passed, value, limit, note)

    @property
    def passed(self):
        return all(r.passed for r in self.results)
