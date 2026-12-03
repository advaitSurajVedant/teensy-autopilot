"""Live view for the bench tool: graphs that scroll as data arrives, the current
instruction with a countdown, and the latest values. Falls back to a one-line
console status when matplotlib isn't installed (`pip install matplotlib`).

Also draws the saved-session plot (plots.png) that goes into each report.
"""
from __future__ import annotations

import threading
import time
from collections import deque

WINDOW_S = 20.0  # seconds of history on screen


def _matplotlib(interactive):
    try:
        import matplotlib
        if not interactive:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        return plt
    except Exception:
        return None


def auto_plots(schemas, streams=None, max_fields=4):
    """Plot groups for streams nobody described: the first few numeric-looking fields."""
    out = []
    for name, fields in schemas.items():
        if name == "health" or (streams and name not in streams):
            continue
        out.append((name, name, fields[1:1 + max_fields]))  # skip the time column
    return out


class LiveView:
    """Call tick() often (it is cheap); it redraws ~8 times a second."""

    def __init__(self, link, plots, title, enabled=True):
        self.link = link
        self.plots = list(plots)  # [(title, stream, [fields])]
        self.title = title
        self.seen = 0
        self.schemas: dict[str, list[str]] = {}
        self.data: dict[tuple[str, str], deque] = {}
        self.latest: dict[str, dict] = {}
        self.health: dict[str, str] = {}
        self.banner = ""
        self.banner_color = "black"
        self.last_draw = 0.0
        self.last_console = 0.0
        self.plt = _matplotlib(True) if enabled else None
        self.fig = None
        if self.plt is not None and self.plots:
            self._make_figure()
        elif enabled and self.plt is None:
            print("    (live graphs need matplotlib: pip install matplotlib; showing text status instead)")

    # ---------------------------------------------------------------- figure
    def _make_figure(self):
        plt = self.plt
        plt.ion()
        n = len(self.plots)
        header_in = 0.55 + 0.17 * (n + 1)  # banner + one status line per graph + health
        height = 2.3 * n + header_in + 0.6
        self.fig, axes = plt.subplots(n, 1, figsize=(10, height), sharex=True, squeeze=False)
        self.axes = [a[0] for a in axes]
        self.lines = {}
        for ax, (ptitle, stream, fields) in zip(self.axes, self.plots):
            ax.set_title(ptitle, loc="left", fontsize=10)
            ax.grid(alpha=0.3)
            ax.ticklabel_format(axis="y", useOffset=False, style="plain")
            for f in fields:
                (ln,) = ax.plot([], [], lw=1.2, label=f)
                self.lines[(stream, f)] = ln
            ax.legend(loc="upper left", fontsize=8, ncol=min(len(fields), 4))
        self.axes[-1].set_xlabel("seconds ago")
        self.banner_text = self.fig.text(0.01, 0.985, "", fontsize=13, weight="bold", va="top")
        self.status_text = self.fig.text(0.01, 1 - 0.45 / height, "", fontsize=9, va="top", family="monospace")
        self.fig.subplots_adjust(top=1 - (header_in + 0.3) / height, bottom=0.6 / height, hspace=0.45)
        try:
            self.fig.canvas.manager.set_window_title(self.title)
        except Exception:
            pass
        plt.show(block=False)

    def set_banner(self, text, color="black"):
        self.banner, self.banner_color = text, color
        self.last_draw = 0  # redraw now

    # ---------------------------------------------------------------- data
    def _ingest(self):
        new = self.link.snapshot(self.seen)
        self.seen += len(new)
        for _, _, line in new:
            if line.startswith("#schema,"):
                parts = line.split(",")
                self.schemas[parts[1]] = parts[2:]
                continue
            if line.startswith("#"):
                continue
            parts = line.split(",")
            names = self.schemas.get(parts[0])
            if not names or len(names) != len(parts) - 1:
                continue
            row = dict(zip(names, parts[1:]))
            if "t_us" in row:
                try:
                    row["t_ms"] = float(row.pop("t_us")) / 1000.0
                except ValueError:
                    continue
            if parts[0] == "health":
                self.health[row["device"]] = f"{row['state']} {float(row['rate_hz']):.0f} Hz"
                continue
            self.latest[parts[0]] = row
            try:
                t = float(row["t_ms"]) / 1000.0
            except ValueError:
                continue
            for (stream, f) in self.lines if self.fig else ():
                if stream == parts[0]:
                    try:
                        v = float(row[f])
                    except (KeyError, ValueError):
                        continue
                    q = self.data.setdefault((stream, f), deque())
                    q.append((t, v))
                    while q and q[0][0] < t - WINDOW_S:
                        q.popleft()

    def _status(self):
        parts = []
        for ptitle, stream, fields in self.plots:
            row = self.latest.get(stream)
            if row:
                parts.append(f"{stream}: " + "  ".join(f"{f}={row.get(f, '?')}" for f in fields))
        hl = "   ".join(f"{d}: {s}" for d, s in self.health.items())
        return "\n".join(parts + ([f"health  {hl}"] if hl else []))

    def tick(self):
        self._ingest()
        now = time.time()
        if self.fig is None:
            if now - self.last_console > 1.0:
                self.last_console = now
                status = self._status().replace("\n", " | ")
                print(f"    [{self.banner}] {status}"[:200])
            return
        if now - self.last_draw < 0.12:
            return
        self.last_draw = now
        if not self.plt.fignum_exists(self.fig.number):
            self.fig = None  # window closed: keep going in text mode
            return
        tmax = max((q[-1][0] for q in self.data.values() if q), default=0.0)
        for ax, (_, stream, fields) in zip(self.axes, self.plots):
            for f in fields:
                q = self.data.get((stream, f))
                if q:
                    self.lines[(stream, f)].set_data([p[0] - tmax for p in q], [p[1] for p in q])
            ax.relim()
            ax.autoscale_view(scalex=False)
            ax.set_xlim(-WINDOW_S, 0.5)
        self.banner_text.set_text(self.banner)
        self.banner_text.set_color(self.banner_color)
        self.status_text.set_text(self._status())
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()

    # ---------------------------------------------------------------- waiting
    def wait(self, seconds, banner=None, color="black"):
        end = time.time() + seconds
        while time.time() < end:
            if banner:
                self.set_banner(banner.format(left=int(end - time.time() + 0.99)), color)
            self.tick()
            time.sleep(0.03)

    def wait_enter(self, text):
        """Show `text`, keep the graphs live, return when Enter is pressed in the terminal."""
        print(f"\n>>> {text}\n    Press Enter in this terminal when ready... ", end="", flush=True)
        done = threading.Event()
        threading.Thread(target=lambda: (input(), done.set()), daemon=True).start()
        self.set_banner(f"DO THIS: {text}   (then press Enter in the terminal)", "darkorange")
        while not done.is_set():
            self.tick()
            time.sleep(0.03)

    def save(self, path):
        if self.fig is not None:
            try:
                self.fig.savefig(path, dpi=110)
            except Exception:
                pass

    def close(self):
        if self.fig is not None:
            self.plt.close(self.fig)


def plot_session(session, plots, path, title):
    """Whole-run plot with each phase shaded and labelled (saved as plots.png)."""
    plt = _matplotlib(False)
    if plt is None or not plots:
        return False
    import matplotlib
    plots = [p for p in plots if session.rows.get(p[1])]
    if not plots:
        return False
    fig, axes = plt.subplots(len(plots), 1, figsize=(11, 2.6 * len(plots) + 0.8), sharex=True, squeeze=False)
    colors = matplotlib.colormaps["tab10"]
    spans = {}  # phase -> (t0, t1) from the data timestamps
    for name, rows in session.rows.items():
        for phase, r in rows:
            t = r.get("t_ms")
            if isinstance(t, float) and not phase.startswith("settle:"):
                a, b = spans.get(phase, (t, t))
                spans[phase] = (min(a, t), max(b, t))
    for (a,), (ptitle, stream, fields) in zip(axes, plots):
        rows = [(p, r) for p, r in session.rows[stream]
                if not p.startswith("settle:") and isinstance(r.get("t_ms"), float)]
        for f in fields:
            t, ys, prev = [], [], None
            for p, r in rows:
                v = r.get(f)
                if not isinstance(v, float):
                    continue
                # Break the line between phases and across gaps (don't draw a fake ramp).
                if prev and (p != prev[0] or r["t_ms"] - prev[1] > 1500):
                    t.append(float("nan"))
                    ys.append(float("nan"))
                t.append(r["t_ms"] / 1000.0)
                ys.append(v)
                prev = (p, r["t_ms"])
            if t:
                a.plot(t, ys, lw=1, label=f)
        for i, (phase, (t0, t1)) in enumerate(sorted(spans.items(), key=lambda kv: kv[1][0])):
            if phase in ("setup", "between", "end"):
                continue
            a.axvspan(t0 / 1000.0, t1 / 1000.0, color=colors(i % 10), alpha=0.08)
            a.text((t0 + t1) / 2000.0, 1.0, phase, transform=a.get_xaxis_transform(), ha="center", va="bottom",
                   fontsize=8)
        a.set_title(ptitle, loc="left", fontsize=10, pad=14)
        a.grid(alpha=0.3)
        a.ticklabel_format(axis="y", useOffset=False, style="plain")
        a.legend(loc="upper left", fontsize=8, ncol=min(len(fields), 4))
    axes[-1][0].set_xlabel("board time (s)")
    fig.suptitle(title, fontsize=12)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return True
