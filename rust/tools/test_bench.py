"""Teensy test bench: every module on the board in one window.

    double-click tools/test_bench.bat      (or: .venv\\Scripts\\python tools\\test_bench.py)

It connects by itself when the Teensy runs one of these, and uploads them (with 3 tries):
  "Upload Rust flight"   the flight firmware in this folder
  "Upload firmware"      the C++ test bench (tools/hw_tests/test_bench), for flying from the
                         keyboard, messages over the radio and browsing the SD card

Top bar: one dot per module (IMU, Baro, Airspeed, Lidar, GPS, Radio, SD card):
green = working, yellow = starting / partly working, red = fault, grey = no data yet.

Tabs:
  Sensors   live graph + key number for every sensor, attitude circle, update rates,
            a restart link per sensor.
  Radio     either fly XR1 A -> B from the keyboard like a RadioMaster Pocket (Mode 2), or
            switch to "RadioMaster Pocket" and watch what the real Pocket sends through XR1 B
            (picked automatically when XR1 A isn't connected): sticks, switches, every channel,
            link quality graph, text both ways, ping, and a log of every key and packet (also
            saved to packets.csv). tools/pocket_monitor.bat shows the same in a plain terminal.
  SD card   card info, browse and read files, write a line of text and read it back,
            record the sensors to a CSV on the card and plot it back off the card,
            1 MiB speed test.
  Console   every '#' line from the board; type any console command.

Keys (Mode 2, like the Pocket; paused while you type in a text box):
    W / S     throttle up / down (stays)       A / D    yaw (springs back)
    arrows    pitch and roll (spring back)     Shift    half stick throw
    1 2 3 4   flip SA, SB, SC, SD              Space    SE (momentary)
    [ ]       S1 pot down / up                 Esc      throttle zero, all switches off
Keys go by physical position (scan code), so they work on Dvorak too.

The test bench firmware drives no servo outputs. The Rust flight firmware does, right after
boot: leave the servo pins empty, the outputs haven't been tested with a servo or an ESC.
Logs: bench_results/test_bench/<date-time>/ (serial.log, ui.log, packets.csv, upload.log).
"""
from __future__ import annotations

import argparse
import math
import os
import queue
import subprocess
import sys
import threading
import time
import traceback
from collections import deque
from datetime import datetime
from pathlib import Path

try:
    import serial
    import tkinter as tk
    from serial.tools import list_ports
    from tkinter import messagebox, ttk
except ImportError as e:
    sys.exit(f"{e}. Follow the setup in rust/README.md. On Ubuntu and Debian that includes python3-tk.")

sys.path.insert(0, str(Path(__file__).resolve().parent))
from firmware_upload import pio_command  # noqa: E402
from radio_lab_model import (CHANNEL_NAMES, CHANNELS, US_MAX, US_MIN, Handset, LabState,  # noqa: E402
                             SensorModel, us_to_stick, us_to_throttle)

ROOT = Path(__file__).resolve().parents[1]
SKETCH = ROOT / "tools" / "hw_tests" / "test_bench"
TEENSY_VID = 0x16C0
RC_HZ = 50
STALE_S = 3.0

SENSORS = [("imu", "IMU", "BNO085"), ("baro", "Baro", "MS5611"), ("airspeed", "Airspeed", "MS4525DO"),
           ("range", "Lidar", "VL53L1X"), ("gps", "GPS", "PA1010D")]
EXPECTED_HZ = {"imu": 100, "baro": 50, "airspeed": 50, "range": 10, "gps": 5}
QUICK_COMMANDS = ["led on", "led off", "led blink", "status"]

UI_FONT = "Segoe UI"
MONO = "Consolas"
BG = "#1f2329"
PANEL = "#2a2f36"
GRID = "#3a4049"
GREY = "#5b636e"
FG = "#e6e6e6"
DIM = "#8a919a"
ACCENT = "#4fa3ff"
GOOD = "#3ccf6e"
WARN = "#f0b429"
BAD = "#ef5b5b"
RXC = "#ff9f43"     # what the receiver delivered
PURPLE = "#b48cff"
SKY = "#1d3b5c"
GROUND = "#5a3f22"

# Physical key positions (PC/AT scan codes), so WASD works on any keyboard layout
# (on Dvorak the W/S/D keys type , o e). Arrows / Esc come from the keysym.
SCAN_TO_KEY = {0x02: "1", 0x03: "2", 0x04: "3", 0x05: "4", 0x11: "w", 0x1E: "a", 0x1F: "s", 0x20: "d",
               0x1A: "bracketleft", 0x1B: "bracketright", 0x39: "space", 0x01: "escape",
               0x2A: "shift_l", 0x36: "shift_r"}
# Fallback without scan codes: the same physical keys on a Dvorak layout
DVORAK_ALIASES = {"comma": "w", "o": "s", "e": "d", "slash": "bracketleft", "equal": "bracketright",
                  "exclam": "1", "at": "2", "numbersign": "3", "dollar": "4"}
FLIGHT_KEYS = {"w", "a", "s", "d", "up", "down", "left", "right", "1", "2", "3", "4", "space", "escape",
               "bracketleft", "bracketright", "shift_l", "shift_r"}
TEXT_CLASSES = ("TEntry", "Entry", "TCombobox", "Listbox", "popdown")


def physical_key(event) -> str:
    keysym = (event.keysym or "").lower()
    if keysym in ("up", "down", "left", "right", "escape"):
        return keysym
    if sys.platform == "win32":
        try:
            import ctypes
            scan = ctypes.windll.user32.MapVirtualKeyW(int(event.keycode), 0)  # MAPVK_VK_TO_VSC
            if scan in SCAN_TO_KEY:
                return SCAN_TO_KEY[scan]
        except Exception:
            pass
    return DVORAK_ALIASES.get(keysym, keysym)


def teensy_ports() -> list[str]:
    return [p.device for p in list_ports.comports() if p.vid == TEENSY_VID]


def describe_ports() -> str:
    out = []
    for p in list_ports.comports():
        tag = "TEENSY" if p.vid == TEENSY_VID else (f"vid {p.vid:04X}" if p.vid else "no vid")
        out.append(f"{p.device} ({tag}, {p.description})")
    return "; ".join(out) or "no serial ports at all"


def fmt(v: float) -> str:
    a = abs(v)
    if a >= 1000:
        return f"{v:.0f}"
    if a >= 10:
        return f"{v:.1f}"
    return f"{v:.2f}"


def baro_alt(p: float, p0: float) -> float:
    """Height above the reference pressure p0, metres (standard atmosphere)."""
    if p <= 0 or p0 <= 0:
        return 0.0
    return 44330.0 * (1.0 - (p / p0) ** 0.190295)


def kv(parts: list[str]) -> dict:
    out = {}
    for p in parts:
        k, sep, v = p.partition("=")
        if sep:
            out[k] = v
    return out


class TestBench:
    def __init__(self, root: tk.Tk, port: str | None):
        self.root = root
        self.hs = Handset()
        self.state = LabState()
        self.sensors = SensorModel()
        self.lines: queue.Queue = queue.Queue(50000)
        self.link: serial.Serial | None = None
        self.link_lock = threading.Lock()
        self.stop_reader = threading.Event()
        self.fixed_port = port
        self.uploading = False
        self.upload_errors: list[str] = []
        self.last_tick = time.monotonic()
        self.next_connect = time.monotonic() + 0.3
        self.next_rc = self.next_hello = self.next_ping = 0.0
        self.next_slow_draw = self.next_dots = 0.0
        self.connected_at = 0.0
        self.hello_warned = True
        self.last_schema_request = 0.0
        self.warned: set = set()
        self.errors_seen: set = set()
        self.pending_release: dict[str, str] = {}
        self.switch_sent_at: dict[int, tuple[float, int]] = {}
        self.switch_latency = ""
        self.pocket_auto_done = False  # switched to Pocket mode by itself once already
        self.no_a_since = 0.0
        self.link_hist: deque = deque(maxlen=400)     # (t, up_lq, down_lq, up_rssi, down_rssi)
        self.lines_seen = 0
        self.line_rate = 0.0
        self.rate_mark = (time.monotonic(), 0)
        self.baro_ref = 0.0
        self.ctrl_mode = ""
        self.fw_outdated = False     # board runs test bench firmware older than this UI (no SD commands)
        self.fw_check_at = 0.0
        self.last_sd_cmd_at = 0.0
        # SD card
        self.sd_status = ""          # "", "ok", "spi", "fail"
        self.sd_info: dict = {}
        self.sd_error = ""
        self.sd_speed: dict = {}
        self.sd_speed_running = False
        self.sd_speed_started = 0.0
        self.sd_read: dict | None = None      # file being read back
        self.sd_verify: tuple[str, str] | None = None  # (path, text) to compare after a write
        self.sd_recording = ""
        self.sd_graph_mode = "none"           # none | rec | file
        self.sd_file_data: dict = {}
        self.sd_visited = False
        # Rust flight firmware (logs to LOGnnnn.CSV by itself; sd start|stop|verify|status)
        self.rust_sd: dict = {}               # last #sd_result: action, ok, file, bytes
        self.rust_sd_diag = ""
        self.rust_sd_file = ""
        self.rust_announced = False
        self.rust_logging = True              # the Rust logger has a file open
        self.restarts: dict = {}              # stream -> {"at", "errors0", "done"} after a 'restart' click
        self.log_dir = ROOT / "bench_results" / "test_bench" / datetime.now().strftime("%Y%m%d-%H%M%S")
        self.log_file = None
        self.ui_log = None
        self.packet_csv = None
        self.last_notice = ""

        root.title("Teensy test bench")
        root.configure(bg=BG)
        w, h = min(1320, root.winfo_screenwidth() - 20), min(860, root.winfo_screenheight() - 70)
        root.geometry(f"{w}x{h}+5+5")
        root.minsize(1100, 700)
        root.report_callback_exception = self.callback_error
        self._style()
        self._build_top(port)
        self.statusbar = tk.Label(root, text="", anchor="w", justify="left", bg=PANEL, fg=FG,
                                  font=(UI_FONT, 10), padx=10, pady=4)
        self.statusbar.pack(side="bottom", fill="x")
        self.tabs = ttk.Notebook(root)
        self.tabs.pack(fill="both", expand=True, padx=10, pady=(0, 8))
        self.sensors_tab = self._tab("Sensors")
        self.radio_tab = self._tab("Radio (keyboard handset)")
        self.sd_tab = self._tab("SD card")
        self.console_tab = self._tab("Console")
        self._build_sensors(self.sensors_tab)
        self._build_radio(self.radio_tab)
        self._build_sd(self.sd_tab)
        self._build_console(self.console_tab)
        self.tabs.bind("<<NotebookTabChanged>>", lambda e: self.tab_changed())

        # Flight keys are caught before any widget sees them (so Space doesn't press a
        # focused button and arrows don't switch tabs), except while typing in a text box.
        self._install_key_capture(root)
        root.bind_class("FlightKeys", "<KeyPress>", self.on_key)
        root.bind_class("FlightKeys", "<KeyRelease>", self.on_key)
        root.bind("<FocusOut>", lambda e: self.hs.release_all())
        root.after(400, self.fly_focus)
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(20, self.tick)
        root.after(300, lambda: self.notify("Started. Serial ports: " + describe_ports()))

    # ================================================================ layout
    def _style(self):
        style = ttk.Style(self.root)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        for name in ("TFrame", "TLabelframe"):
            style.configure(name, background=BG)
        style.configure("TLabelframe", bordercolor=GRID)
        style.configure("TLabelframe.Label", background=BG, foreground=FG, font=(UI_FONT, 10, "bold"))
        style.configure("TLabel", background=BG, foreground=FG)
        style.configure("Dim.TLabel", foreground=DIM)
        style.configure("TCheckbutton", background=BG, foreground=FG)
        style.map("TCheckbutton", background=[("active", BG)])
        style.configure("TRadiobutton", background=BG, foreground=FG)
        style.map("TRadiobutton", background=[("active", BG)])
        style.configure("TButton", padding=(8, 3))
        style.configure("Small.TButton", padding=(4, 1))
        style.configure("Warn.TButton", padding=(8, 3), background=WARN, foreground="#111",
                        font=(UI_FONT, 10, "bold"))
        style.map("Warn.TButton", background=[("active", "#ffd166")])
        style.configure("TNotebook", background=BG, borderwidth=0)
        style.configure("TNotebook.Tab", padding=(16, 5), font=(UI_FONT, 10, "bold"))
        style.configure("Treeview", background=PANEL, fieldbackground=PANEL, foreground=FG, font=(MONO, 10),
                        rowheight=20, borderwidth=0)
        style.configure("Treeview.Heading", font=(UI_FONT, 9, "bold"))
        style.map("Treeview", background=[("selected", "#35567a")])

    def _tab(self, title: str) -> ttk.Frame:
        tab = ttk.Frame(self.tabs)
        self.tabs.add(tab, text=title)
        return tab

    def _build_top(self, port):
        bar = tk.Frame(self.root, bg=BG)
        bar.pack(fill="x", padx=10, pady=(8, 6))
        self.port_var = tk.StringVar(value=port or "")
        self.port_box = ttk.Combobox(bar, textvariable=self.port_var, width=9, state="readonly",
                                     values=teensy_ports(), postcommand=self.refresh_ports)
        self.port_box.pack(side="left")
        self.connect_btn = ttk.Button(bar, text="Connect", command=self.toggle_connection)
        self.connect_btn.pack(side="left", padx=4)
        self.upload_btn = ttk.Button(bar, text="Upload firmware", command=self.upload)
        self.upload_btn.pack(side="left", padx=4)
        self.upload_rust_btn = ttk.Button(bar, text="Upload Rust flight", command=lambda: self.upload("rust"))
        self.upload_rust_btn.pack(side="left", padx=(0, 16))
        self.dots = {}
        for key, title in [(s, t) for s, t, _ in SENSORS] + [("radio", "Radio"), ("sd", "SD card")]:
            lbl = tk.Label(bar, text=f"● {title}", bg=BG, fg=GREY, font=(UI_FONT, 10, "bold"), padx=5)
            lbl.pack(side="left")
            self.dots[key] = lbl
        self.status = tk.Label(bar, text="  not connected  ", bg=BAD, fg="#111", font=(UI_FONT, 10, "bold"),
                               padx=8, pady=2)
        self.status.pack(side="right")
        self.status_text = ""

    # ---------------------------------------------------------------- sensors tab
    def _build_sensors(self, tab):
        grid = ttk.Frame(tab)
        grid.pack(fill="both", expand=True, pady=(6, 0))
        self.panels = {}
        for i, key in enumerate(["imu", "baro", "airspeed", "range", "gps", "health"]):
            c = tk.Canvas(grid, bg=PANEL, highlightthickness=0, width=400, height=300)
            c.grid(row=i // 3, column=i % 3, sticky="nsew", padx=4, pady=4)
            self.panels[key] = c
        for col in range(3):
            grid.columnconfigure(col, weight=1, uniform="col")
        for row in range(2):
            grid.rowconfigure(row, weight=1, uniform="row")
        hc = self.panels["health"]
        for stream, _, _ in SENSORS:
            hc.tag_bind(f"restart_{stream}", "<Button-1>", lambda e, s=stream: self.restart_sensor(s))
        self.panels["baro"].tag_bind("zero_alt", "<Button-1>", lambda e: self.zero_altitude())

    # ---------------------------------------------------------------- radio tab
    def _build_radio(self, tab):
        left = ttk.Frame(tab, width=548)
        left.pack(side="left", fill="y", pady=(6, 0))
        left.pack_propagate(False)  # the handset sets the width; nothing may widen it
        right = ttk.Frame(tab)
        right.pack(side="left", fill="both", expand=True, padx=(10, 0), pady=(6, 0))
        self._build_handset(left)

        top = ttk.Frame(right)
        top.pack(fill="x")
        chbox = ttk.LabelFrame(top, text="What you send vs what XR1 B receives (us)")
        self.ch_box = chbox
        chbox.pack(side="left", fill="y")
        self.cc = tk.Canvas(chbox, width=392, height=12 * 22 + 30, bg=PANEL, highlightthickness=0)
        self.cc.pack(padx=6, pady=6)
        self._build_channels()
        linkbox = ttk.LabelFrame(top, text="Link quality (last 2 min)")
        linkbox.pack(side="left", fill="both", expand=True, padx=(8, 0))
        self.lc = tk.Canvas(linkbox, height=12 * 22 + 30, bg=PANEL, highlightthickness=0)
        self.lc.pack(fill="both", expand=True, padx=6, pady=6)

        fcbox = ttk.LabelFrame(right, text="Flight controller on the Teensy (no outputs):   blue = your stick,   "
                                           "green = controller output")
        fcbox.pack(fill="x", pady=(6, 0))
        self.fc = tk.Canvas(fcbox, height=46, bg=PANEL, highlightthickness=0)
        self.fc.pack(fill="x", padx=6, pady=6)

        self._build_messages(left)
        self._build_packets(right)

    def _build_messages(self, parent):
        msg = ttk.LabelFrame(parent, text="Text over the air (custom CRSF frames)")
        msg.pack(fill="both", expand=True, pady=(6, 0))
        row = ttk.Frame(msg)
        row.pack(fill="x", padx=6, pady=(6, 2))
        self.msg_entry = ttk.Entry(row, width=14)
        self.msg_entry.pack(side="left", fill="x", expand=True)
        self.msg_entry.bind("<Return>", lambda e: self.send_up())
        for text, cmd in (("Send up", self.send_up), ("Send down", self.send_down), ("Ping", self.ping)):
            ttk.Button(row, text=text, command=cmd, style="Small.TButton", width=9).pack(side="left", padx=(4, 0))
        row2 = ttk.Frame(msg)
        row2.pack(fill="x", padx=6, pady=(2, 2))
        ttk.Label(row2, text="Receiver side answers:", style="Dim.TLabel").pack(side="left")
        for cmd in QUICK_COMMANDS:
            ttk.Button(row2, text=cmd, command=lambda c=cmd: self.send_up(c), style="Small.TButton",
                       width=8).pack(side="left", padx=(4, 0))
        self.msg_log = tk.Text(msg, height=3, bg=PANEL, fg=FG, relief="flat", font=(MONO, 9), takefocus=0,
                               wrap="none")
        self.msg_log.pack(fill="both", expand=True, padx=6, pady=(2, 6))
        for tag, color in (("up", ACCENT), ("down", RXC), ("dim", DIM), ("bad", BAD), ("ok", GOOD)):
            self.msg_log.tag_configure(tag, foreground=color)
        self.msg_log.configure(state="disabled")

    def _build_handset(self, parent):
        box = ttk.LabelFrame(parent, text="Keyboard handset (Mode 2, like the RadioMaster Pocket)")
        box.pack(fill="x")
        self.hs_box = box
        self.hc = tk.Canvas(box, width=520, height=430, bg=PANEL, highlightthickness=0)
        self.hc.pack(padx=6, pady=6)
        self.hc.bind("<Button-1>", lambda e: self.fly_focus(), add="+")
        c = self.hc
        self.switch_boxes = {}
        for i, name in enumerate(["SA", "SB", "SC", "SD", "SE"]):
            x = 30 + i * 98
            r = c.create_rectangle(x, 12, x + 86, 66, outline=DIM, width=2, fill=BG)
            c.create_text(x + 43, 24, text=name, fill=FG, font=(UI_FONT, 11, "bold"))
            t = c.create_text(x + 43, 48, text="", fill=FG, font=(UI_FONT, 9))
            ch = self.hs.switches[name].channel
            c.create_text(x + 43, 76, text=f"ch{ch}  key {'1234'[i] if i < 4 else 'Space'}", fill=DIM,
                          font=(UI_FONT, 8))
            self.switch_boxes[name] = (r, t)
            for item in (r, t):
                c.tag_bind(item, "<Button-1>", lambda e, n=name: self.click_switch(n, True))
                c.tag_bind(item, "<ButtonRelease-1>", lambda e, n=name: self.click_switch(n, False))
        self.gimbals = {}
        for side, x0 in (("left", 30), ("right", 290)):
            g = c.create_rectangle(x0, 96, x0 + 200, 296, outline=DIM, width=2, fill=BG)
            c.create_line(x0 + 100, 96, x0 + 100, 296, fill=GRID)
            c.create_line(x0, 196, x0 + 200, 196, fill=GRID)
            ring = c.create_oval(0, 0, 0, 0, outline=RXC, width=3)
            dot = c.create_oval(0, 0, 0, 0, fill=ACCENT, outline="")
            self.gimbals[side] = (x0, ring, dot)
            for item in (g, dot):
                c.tag_bind(item, "<B1-Motion>", lambda e, s=side: self.drag(s, e))
                c.tag_bind(item, "<Button-1>", lambda e, s=side: self.drag(s, e))
                c.tag_bind(item, "<ButtonRelease-1>", lambda e, s=side: self.drag_end(s))
        c.create_text(130, 308, text="W/S throttle   A/D yaw", fill=DIM, font=(UI_FONT, 9))
        c.create_text(390, 308, text="arrows: pitch / roll", fill=DIM, font=(UI_FONT, 9))
        c.create_oval(30, 326, 42, 338, fill=ACCENT, outline="", tags=("kb_only",))
        c.create_text(48, 332, text="what you send", anchor="w", fill=FG, font=(UI_FONT, 9), tags=("kb_only",))
        c.create_oval(160, 326, 172, 338, outline=RXC, width=3)
        c.create_text(178, 332, text="what the receiver delivered", anchor="w", fill=FG, font=(UI_FONT, 9))
        c.create_text(30, 358, text="S1 pot  [ ]", anchor="w", fill=FG, font=(UI_FONT, 9))
        c.create_rectangle(110, 352, 490, 364, outline=DIM)
        self.pot_bar = c.create_rectangle(110, 352, 110, 364, fill=ACCENT, outline="")
        c.create_text(30, 386, text="keys held:", anchor="w", fill=DIM, font=(UI_FONT, 9))
        self.key_caps = {}
        caps = [("w", "W"), ("a", "A"), ("s", "S"), ("d", "D"), ("up", "Up"), ("down", "Dn"), ("left", "Lt"),
                ("right", "Rt"), ("shift", "Shift"), ("space", "Space"), ("bracketleft", "["), ("bracketright", "]")]
        x = 30
        for key, label in caps:
            w = 22 + 7 * max(0, len(label) - 1)
            r = c.create_rectangle(x, 398, x + w, 422, outline=DIM, fill=BG)
            c.create_text(x + w / 2, 410, text=label, fill=FG, font=(UI_FONT, 9, "bold"))
            self.key_caps[key] = r
            x += w + 4
        # shown over the handset while a text box has the keyboard
        self.pause_box = c.create_rectangle(0, 0, 0, 0, fill="#3d3217", outline=WARN, width=2)
        self.pause_text = c.create_text(260, 200, text="", fill=WARN, font=(UI_FONT, 12, "bold"), justify="center")
        c.tag_bind(self.pause_box, "<Button-1>", lambda e: self.fly_focus())
        c.tag_bind(self.pause_text, "<Button-1>", lambda e: self.fly_focus())

        self.key_label = tk.Label(parent, text="", anchor="w", bg=BG, font=(UI_FONT, 10, "bold"))
        self.key_label.pack(anchor="w", pady=(4, 0))
        ttk.Label(parent, style="Dim.TLabel", justify="left", text=(
            "SB picks the controller (up MANUAL, mid/down STABILIZE). Shift = half throw. Esc = throttle\n"
            "zero + switches off. Keys go by position, so WASD works on Dvorak too.")).pack(anchor="w")
        src = ttk.Frame(parent)
        src.pack(fill="x", pady=(4, 0))
        ttk.Label(src, text="Fly from:").pack(side="left")
        self.source = tk.StringVar(value="keyboard")
        for value, text in (("keyboard", "Keyboard (Teensy -> XR1 A)"), ("pocket", "RadioMaster Pocket (-> XR1 B)")):
            ttk.Radiobutton(src, text=text, value=value, variable=self.source, takefocus=0,
                            command=lambda: self.set_source(self.source.get(), "you picked it")).pack(side="left",
                                                                                                    padx=4)
        row = ttk.Frame(parent)
        row.pack(fill="x", pady=(4, 0))
        self.tx_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(row, text="Transmitter on", variable=self.tx_var,
                        command=self.send_tx_state).pack(side="left")
        self.latency_label = ttk.Label(row, text="", style="Dim.TLabel")
        self.latency_label.pack(side="left", padx=10)

    def _build_channels(self):
        c = self.cc
        c.create_text(8, 10, text="ch", anchor="w", fill=DIM, font=(UI_FONT, 8))
        c.create_text(296, 10, text="sent  recv  diff", anchor="w", fill=DIM, font=(UI_FONT, 8), tags=("kb_only",))
        c.create_rectangle(110, 5, 120, 13, fill=ACCENT, outline="", tags=("kb_only",))
        c.create_text(123, 9, text="sent", anchor="w", fill=DIM, font=(UI_FONT, 8), tags=("kb_only",))
        c.create_rectangle(160, 5, 170, 13, fill=RXC, outline="")
        c.create_text(173, 9, text="received", anchor="w", fill=DIM, font=(UI_FONT, 8))
        self.ch_items = []
        for i in range(CHANNELS):
            y = 24 + i * 22
            c.create_text(8, y + 8, text=f"{i + 1:>2} {CHANNEL_NAMES[i]}", anchor="w", fill=FG, font=(MONO, 9))
            c.create_rectangle(96, y + 1, 290, y + 15, outline=GRID)
            c.create_line(193, y - 1, 193, y + 17, fill=GRID)
            sent = c.create_rectangle(96, y + 2, 96, y + 8, fill=ACCENT, outline="")
            got = c.create_rectangle(96, y + 9, 96, y + 14, fill=RXC, outline="")
            txt = c.create_text(296, y + 8, text="", anchor="w", fill=FG, font=(MONO, 9))
            self.ch_items.append((sent, got, txt))

    def _build_packets(self, parent):
        box = ttk.LabelFrame(parent, text="Packet log (also saved to packets.csv)")
        box.pack(fill="both", expand=True, pady=(6, 0))
        bar = ttk.Frame(box)
        bar.pack(fill="x", padx=6, pady=(4, 2))
        self.packets_paused = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text="Pause", variable=self.packets_paused).pack(side="left")
        ttk.Button(bar, text="Clear", command=lambda: self.packet_tree.delete(*self.packet_tree.get_children())
                   ).pack(side="left", padx=4)
        self.show_kinds = {}
        for kind, label in (("KEY", "keys"), ("SENT", "sent"), ("RECV", "received"), ("MSG", "messages"),
                            ("LINK", "link")):
            var = tk.BooleanVar(value=True)
            ttk.Checkbutton(bar, text=label, variable=var).pack(side="left", padx=3)
            self.show_kinds[kind] = var
        cols = ("time", "kind", "ch1", "ch2", "ch3", "ch4", "ch5", "ch6", "ch7", "ch8", "ch9", "ch10", "info")
        heads = ("time", "what", "roll", "pitch", "thr", "yaw", "SA", "SB", "SC", "SD", "SE", "S1", "info")
        frame = ttk.Frame(box)
        frame.pack(fill="both", expand=True, padx=6, pady=(0, 6))
        tree = ttk.Treeview(frame, columns=cols, show="headings", height=6)
        for col, head in zip(cols, heads):
            tree.heading(col, text=head)
            tree.column(col, width={"time": 110, "kind": 46, "info": 260}.get(col, 40),
                        anchor="w" if col in ("time", "kind", "info") else "e", stretch=col == "info")
        scroll = ttk.Scrollbar(frame, orient="vertical", command=tree.yview)
        tree.configure(yscrollcommand=scroll.set)
        tree.pack(side="left", fill="both", expand=True)
        scroll.pack(side="left", fill="y")
        for kind, color in (("KEY", WARN), ("SENT", ACCENT), ("RECV", RXC), ("MSG", GOOD), ("LINK", DIM),
                            ("ERR", BAD)):
            tree.tag_configure(kind, foreground=color)
        self.packet_tree = tree
        self.last_sent_row = None
        self.last_recv_row = None
        self.last_sent_row_at = 0.0
        self.last_recv_row_at = 0.0
        self.last_link_row = 0.0
        self.sent_history: deque = deque()

    # ---------------------------------------------------------------- SD tab
    def _build_sd(self, tab):
        left = ttk.Frame(tab, width=430)
        left.pack(side="left", fill="y", pady=(6, 0))
        left.pack_propagate(False)
        right = ttk.Frame(tab)
        right.pack(side="left", fill="both", expand=True, padx=(10, 0), pady=(6, 0))

        card = ttk.LabelFrame(left, text="Card")
        card.pack(fill="x")
        row = ttk.Frame(card)
        row.pack(fill="x", padx=6, pady=(6, 0))
        ttk.Button(row, text="Check card", command=self.sd_check).pack(side="left")
        ttk.Button(row, text="1 MiB speed test", command=self.sd_speed_test).pack(side="left", padx=6)
        self.sd_card_canvas = tk.Canvas(card, height=140, bg=PANEL, highlightthickness=0)
        self.sd_card_canvas.pack(fill="x", padx=6, pady=6)

        files = ttk.LabelFrame(left, text="Files on the card")
        files.pack(fill="both", expand=True, pady=(6, 0))
        row = ttk.Frame(files)
        row.pack(fill="x", padx=6, pady=(6, 2))
        ttk.Button(row, text="Refresh", command=self.sd_refresh).pack(side="left")
        ttk.Button(row, text="Read selected", command=self.sd_read_selected).pack(side="left", padx=4)
        ttk.Button(row, text="Delete selected", command=self.sd_delete_selected).pack(side="left")
        frame = ttk.Frame(files)
        frame.pack(fill="both", expand=True, padx=6, pady=(2, 6))
        tree = ttk.Treeview(frame, columns=("size",), show="tree headings", selectmode="browse")
        tree.heading("#0", text="name")
        tree.heading("size", text="size")
        tree.column("#0", width=260)
        tree.column("size", width=90, anchor="e")
        scroll = ttk.Scrollbar(frame, orient="vertical", command=tree.yview)
        tree.configure(yscrollcommand=scroll.set)
        tree.pack(side="left", fill="both", expand=True)
        scroll.pack(side="left", fill="y")
        tree.tag_configure("dir", foreground=ACCENT)
        tree.tag_configure("ours", foreground=GOOD)
        tree.bind("<<TreeviewOpen>>", lambda e: self.sd_open_folder())
        tree.bind("<Double-1>", lambda e: self.sd_read_selected(quiet=True))
        self.sd_tree = tree
        self.sd_loaded: set = set()
        ttk.Label(left, style="Dim.TLabel", justify="left", wraplength=420, text=(
            "Green = made by the test bench (in /BENCH). EdgeTX's own files are read-only here. "
            "Double-click a file to read it.")).pack(anchor="w", pady=(2, 0))

        wbox = ttk.LabelFrame(right, text="Write to the card (appends a line to /BENCH/<file>, then reads it back)")
        wbox.pack(fill="x")
        row = ttk.Frame(wbox)
        row.pack(fill="x", padx=6, pady=6)
        ttk.Label(row, text="file").pack(side="left")
        self.sd_name = ttk.Entry(row, width=13)
        self.sd_name.insert(0, "NOTES.TXT")
        self.sd_name.pack(side="left", padx=(4, 10))
        ttk.Label(row, text="text").pack(side="left")
        self.sd_text_entry = ttk.Entry(row)
        self.sd_text_entry.insert(0, "hello from the test bench")
        self.sd_text_entry.pack(side="left", fill="x", expand=True, padx=4)
        self.sd_text_entry.bind("<Return>", lambda e: self.sd_write())
        ttk.Button(row, text="Write line", command=self.sd_write).pack(side="left")
        self.sd_write_label = tk.Label(wbox, text="", anchor="w", bg=BG, fg=DIM, font=(UI_FONT, 10))
        self.sd_write_label.pack(fill="x", padx=6, pady=(0, 6))

        rbox = ttk.LabelFrame(right, text="Record the sensors to the card (20 lines/s), then read it back off the card")
        rbox.pack(fill="x", pady=(6, 0))
        row = ttk.Frame(rbox)
        row.pack(fill="x", padx=6, pady=6)
        self.rec_btn = ttk.Button(row, text="Start recording", command=self.sd_rec_toggle)
        self.rec_btn.pack(side="left")
        self.rec_label = tk.Label(row, text="not recording", anchor="w", bg=BG, fg=DIM, font=(UI_FONT, 10))
        self.rec_label.pack(side="left", padx=10)

        gbox = ttk.LabelFrame(right, text="Graph")
        gbox.pack(fill="x", pady=(6, 0))
        self.sd_graph = tk.Canvas(gbox, height=230, bg=PANEL, highlightthickness=0)
        self.sd_graph.pack(fill="x", padx=6, pady=6)

        vbox = ttk.LabelFrame(right, text="File contents (read back from the card)")
        vbox.pack(fill="both", expand=True, pady=(6, 0))
        self.sd_view_label = tk.Label(vbox, text="nothing read yet", anchor="w", bg=BG, fg=DIM, font=(UI_FONT, 9))
        self.sd_view_label.pack(fill="x", padx=6, pady=(4, 0))
        frame = ttk.Frame(vbox)
        frame.pack(fill="both", expand=True, padx=6, pady=(2, 6))
        self.sd_view = tk.Text(frame, bg=PANEL, fg=FG, relief="flat", font=(MONO, 9), takefocus=0, wrap="none")
        scroll = ttk.Scrollbar(frame, orient="vertical", command=self.sd_view.yview)
        self.sd_view.configure(yscrollcommand=scroll.set, state="disabled")
        self.sd_view.pack(side="left", fill="both", expand=True)
        scroll.pack(side="left", fill="y")

    # ---------------------------------------------------------------- console tab
    def _build_console(self, tab):
        bar = ttk.Frame(tab)
        bar.pack(fill="x", pady=8)
        ttk.Label(bar, text="Command:").pack(side="left", padx=4)
        self.cmd_entry = ttk.Entry(bar, width=40)
        self.cmd_entry.pack(side="left", padx=4)
        self.cmd_entry.bind("<Return>", lambda e: self.send_console_entry())
        ttk.Button(bar, text="Send", command=self.send_console_entry).pack(side="left")
        for cmd in ("status", "params", "help"):
            ttk.Button(bar, text=cmd, command=lambda c=cmd: self.console_cmd(c)).pack(side="left", padx=2)
        self.show_data = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text="show data lines", variable=self.show_data).pack(side="left", padx=10)
        frame = ttk.Frame(tab)
        frame.pack(fill="both", expand=True, padx=4, pady=(0, 6))
        self.console_text = tk.Text(frame, bg=PANEL, fg=FG, relief="flat", font=(MONO, 9), takefocus=0)
        scroll = ttk.Scrollbar(frame, orient="vertical", command=self.console_text.yview)
        self.console_text.configure(yscrollcommand=scroll.set, state="disabled")
        self.console_text.pack(side="left", fill="both", expand=True)
        scroll.pack(side="left", fill="y")

    # ================================================================ errors
    def callback_error(self, exc, val, tb):
        """Any exception in a button/key/timer callback: log it, show it, keep running."""
        self.report_error("".join(traceback.format_exception(exc, val, tb)))

    def report_error(self, text: str):
        first = text.strip().splitlines()[-1] if text.strip() else "error"
        if first not in self.errors_seen:
            self.errors_seen.add(first)
            try:
                self.log_dir.mkdir(parents=True, exist_ok=True)
                with (self.log_dir / "ui.log").open("a", encoding="utf-8") as f:
                    f.write(f"{time.strftime('%H:%M:%S')} [bug] {text}\n")
            except OSError:
                pass
            try:
                self.notify(f"UI error (kept running; details in ui.log): {first[:120]}", "error")
            except Exception:
                pass

    # ================================================================ keyboard
    def _install_key_capture(self, widget):
        tags = widget.bindtags()
        if "FlightKeys" not in tags:
            widget.bindtags(("FlightKeys",) + tags)
        if isinstance(widget, (ttk.Button, ttk.Checkbutton, ttk.Notebook, tk.Text, ttk.Treeview)):
            try:
                widget.configure(takefocus=0)
            except tk.TclError:
                pass
        for child in widget.winfo_children():
            self._install_key_capture(child)

    def fly_focus(self):
        """Give the keyboard back to the handset (out of any text box)."""
        try:
            self.hc.focus_set()
        except tk.TclError:
            pass

    def widget_class(self, path) -> str:
        """Tk class of a widget (or widget path), never raising. A combobox's dropdown list
        isn't a tkinter object at all (focus_get() raises KeyError 'popdown' there)."""
        path = str(path or "")
        if not path:
            return ""
        if "popdown" in path:
            return "popdown"
        try:
            return str(self.root.tk.call("winfo", "class", path))
        except tk.TclError:
            return ""

    def typing(self) -> bool:
        try:
            path = self.root.tk.call("focus")
        except tk.TclError:
            return False
        return self.widget_class(path) in TEXT_CLASSES

    def on_key(self, e):
        key = physical_key(e)
        if self.typing() or self.widget_class(e.widget) in TEXT_CLASSES:
            if key == "escape" and e.type == tk.EventType.KeyPress:
                self.fly_focus()
                return "break"
            return None  # let the text box have it
        if key not in FLIGHT_KEYS:
            return None
        if self.pocket():
            if key == "escape" and e.type == tk.EventType.KeyPress:
                self.notify("Pocket mode: the keyboard doesn't fly. Pick 'Keyboard' under the handset to use it.",
                            "info", repeat=False)
            return "break"
        if e.type == tk.EventType.KeyPress:
            if key in self.pending_release:  # X11 auto-repeat sends release+press pairs
                self.root.after_cancel(self.pending_release.pop(key))
                return "break"
            if key not in self.hs.held:
                self.packet_row("KEY", info=f"{self.key_name(key)} down")
            changed = self.hs.key_down(key)
            if changed:
                self.switch_changed(changed)
        else:
            def release(k=key):
                self.pending_release.pop(k, None)
                if k in self.hs.held:
                    self.packet_row("KEY", info=f"{self.key_name(k)} up")
                changed = self.hs.key_up(k)
                if changed:
                    self.switch_changed(changed)
            self.pending_release[key] = self.root.after(25, release)
        return "break"

    @staticmethod
    def key_name(key: str) -> str:
        return {"bracketleft": "[", "bracketright": "]", "shift_l": "Shift", "shift_r": "Shift",
                "space": "Space", "escape": "Esc", "up": "Up", "down": "Down", "left": "Left",
                "right": "Right"}.get(key, key.upper())

    def click_switch(self, name: str, down: bool):
        self.fly_focus()
        if self.pocket():
            return
        sw = self.hs.switches[name]
        if sw.positions == 0:
            sw.pos = 1 if down else 0
        elif down:
            sw.flip()
        else:
            return
        self.switch_changed(name)

    def switch_changed(self, name: str):
        sw = self.hs.switches[name]
        self.switch_sent_at[sw.channel] = (time.monotonic(), sw.us())
        self.send_rc()  # don't wait for the next 20 ms tick

    def drag(self, side: str, e):
        self.fly_focus()
        if self.pocket():
            return
        x0, _, _ = self.gimbals[side]
        x = max(-1.0, min(1.0, (e.x - (x0 + 100)) / 100))
        y = max(-1.0, min(1.0, (196 - e.y) / 100))
        if side == "left":
            self.hs.mouse_left = (x, (y + 1) / 2)
        else:
            self.hs.mouse_right = (x, y)

    def drag_end(self, side: str):
        if side == "left":
            self.hs.mouse_left = None  # yaw springs back, throttle stays
        else:
            self.hs.mouse_right = None

    # ================================================================ feedback
    def notify(self, text: str, level: str = "info", repeat: bool = True):
        """Result of an action in the status bar (and ui.log). level: info, ok, warn, error."""
        if not repeat and text == self.last_notice:
            return
        self.last_notice = text
        color = {"info": ACCENT, "ok": GOOD, "warn": WARN, "error": BAD}.get(level, FG)
        icon = {"info": "...", "ok": "OK", "warn": "!", "error": "ERROR"}.get(level, "")
        stamp = time.strftime("%H:%M:%S")
        self.statusbar.configure(text=f"{stamp}  {icon}  {text}", fg=color)
        try:
            if self.ui_log is None:
                self.log_dir.mkdir(parents=True, exist_ok=True)
                self.ui_log = (self.log_dir / "ui.log").open("a", encoding="utf-8")
            self.ui_log.write(f"{stamp} [{level}] {text}\n")
            self.ui_log.flush()
        except OSError:
            pass
        if hasattr(self, "console_text"):
            self.console_line(f"[{level}] {text}", force=True)

    def need_connection(self, what: str) -> bool:
        """True if the test bench firmware is answering; otherwise say why not."""
        if self.link is None:
            self.notify(f"{what}: not connected. Click Connect (or Upload firmware if the board has other "
                        "firmware).", "error")
            return False
        if self.rust():
            self.notify(f"{what} needs the C++ test bench firmware; the board runs the Rust flight firmware. "
                        "Click 'Upload firmware' to switch back.", "warn")
            return False
        if not self.ready():
            self.notify(f"{what}: connected to {self.port_var.get()} but the test bench firmware isn't answering. "
                        "Click 'Upload firmware'.", "error")
            return False
        return True

    def need_bench(self, what: str) -> bool:
        if not self.need_connection(what):
            return False
        if not self.state.hello.startswith("test_bench"):
            self.notify(f"{what} needs the test bench firmware (this board runs the radio-only one). "
                        "Click 'Upload firmware'.", "error")
            return False
        if self.fw_outdated:
            self.notify(f"{what}: the board still runs the older firmware ({self.fw_built()}) that has no SD "
                        "commands. Click 'Upload firmware' (yellow, top left; about 40 s), then try again.", "error")
            return False
        return True

    def fw_built(self) -> str:
        parts = self.state.hello.split(",")
        return ("built " + parts[2].replace("dev ", "").strip()) if len(parts) > 2 else "unknown build"

    def set_outdated(self, outdated: bool):
        if outdated == self.fw_outdated:
            return
        self.fw_outdated = outdated
        self.upload_btn.configure(style="Warn.TButton" if outdated else "TButton")
        if outdated:
            self.notify(f"The board runs older test bench firmware ({self.fw_built()}) without the SD card "
                        "commands. Click 'Upload firmware' (about 40 s) to update it.", "warn")

    # ================================================================ serial
    def refresh_ports(self):
        self.port_box["values"] = teensy_ports()

    def toggle_connection(self):
        if self.link:
            self.disconnect()
            self.next_connect = float("inf")
            self.notify("Disconnected. Auto-reconnect is off until you click Connect.", "warn")
        else:
            self.notify("Connecting...", "info")
            self.root.update_idletasks()
            self.connect(from_button=True)
            if self.link is None:
                self.next_connect = time.monotonic() + 3.0  # keep trying in the background

    def connect(self, from_button: bool = False):
        found = teensy_ports()
        wanted = self.fixed_port or self.port_var.get()
        # The COM number can change after an upload (different firmware): fall back
        # to whatever Teensy is plugged in rather than retrying a port that's gone.
        candidates = [p for p in [wanted] + found if p]
        candidates = list(dict.fromkeys(c for c in candidates if c in found or c == self.fixed_port))
        if not candidates:
            self.port_box["values"] = found
            self.notify("Connect: no Teensy serial port found. Check the USB cable; if you just uploaded, the "
                        "firmware may not have started (press the Teensy button). Ports seen: " + describe_ports(),
                        "error", repeat=from_button)
            return
        link, errors, port = None, [], ""
        for port in candidates:
            try:
                link = serial.Serial(port, 115200, timeout=0.05, write_timeout=0.5)
                break
            except serial.SerialException as e:
                errors.append(f"{port}: {str(e)[:50]}")
        if link is None:
            self.notify("Connect: can't open " + "; ".join(errors) +
                        ". Another program has the port: close the dashboard, Arduino serial monitor, "
                        "or bench.py.", "error", repeat=from_button)
            return
        self.port_box["values"] = found
        self.link = link
        self.port_var.set(port)
        self.connect_btn.configure(text="Disconnect")
        self.stop_reader.clear()
        threading.Thread(target=self.read_loop, args=(link,), daemon=True).start()
        self.state.hello = ""
        self.sensors.schemas.clear()
        self.set_outdated(False)
        self.rust_announced = False
        self.rust_logging = True
        self.rust_sd, self.rust_sd_diag, self.rust_sd_file = {}, "", ""
        self.next_hello = 0.0
        self.connected_at = time.monotonic()
        self.hello_warned = False
        self.msg("connected to " + port, "dim")
        self.notify(f"Connected to {port}. Waiting for the firmware to say hello...", "info")

    def disconnect(self):
        self.stop_reader.set()
        with self.link_lock:
            if self.link:
                try:
                    self.link.close()
                except serial.SerialException:
                    pass
            self.link = None
        self.connect_btn.configure(text="Connect")
        self.sd_visited = False  # check the card again after reconnecting
        if self.sd_recording:
            self.sd_recording = ""
            self.rec_btn.configure(text="Start recording")

    def read_loop(self, link: serial.Serial):
        buf = b""
        while not self.stop_reader.is_set():
            try:
                buf += link.read(4096)
            except Exception:
                if not self.stop_reader.is_set():
                    self.lines.put(None)  # lost the port (not a manual disconnect)
                return
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                try:
                    self.lines.put_nowait(raw.decode(errors="replace").rstrip("\r"))
                except queue.Full:
                    pass

    def send(self, text: str):
        with self.link_lock:
            if not self.link:
                return
            try:
                self.link.write((text + "\n").encode())
            except (serial.SerialException, OSError):
                pass

    def ready(self) -> bool:
        """Only talk to the test bench / radio lab firmware (never send rc lines to other firmware)."""
        return self.link is not None and self.state.hello.startswith(("test_bench", "radio_lab"))

    def answering(self) -> bool:
        """Some firmware said hello (C++ test bench, radio lab or Rust)."""
        return self.link is not None and bool(self.state.hello)

    def rust(self) -> bool:
        """The Rust flight firmware ("#hello,flight,rust,<version>"): same sensor streams and
        console as the C++ one, but its radio reads MAVLink and the SD card logs by itself."""
        return self.link is not None and self.state.hello.split(",")[1:2] == ["rust"]

    def send_tx_state(self, quiet: bool = False):
        if quiet:
            if self.ready():
                self.send("tx on" if self.tx_var.get() else "tx off")
            return
        if self.need_connection("Transmitter on/off"):
            self.send("tx on" if self.tx_var.get() else "tx off")
            self.notify("Asked the Teensy to turn RC output to XR1 A " + ("ON" if self.tx_var.get() else "OFF") + "...")

    def pocket(self) -> bool:
        return self.source.get() == "pocket"

    def set_source(self, source: str, why: str):
        self.source.set(source)
        self.hs.release_all()
        if source == "pocket":
            # the Teensy stops driving XR1 A, so nothing competes with the Pocket
            if self.ready():
                self.send("tx off")
            self.ch_box.configure(text="What XR1 B receives from the RadioMaster Pocket (us)")
            self.hs_box.configure(text="RadioMaster Pocket (what XR1 B receives)")
            for canvas in (self.hc, self.cc):
                canvas.itemconfigure("kb_only", state="hidden")
            self.notify(f"Pocket mode ({why}): showing what the RadioMaster Pocket sends through XR1 B. "
                        "The keyboard doesn't fly in this mode.", "ok")
            self.packet_row("MSG", info="source: RadioMaster Pocket -> XR1 B")
        else:
            self.send_tx_state(quiet=True)
            self.ch_box.configure(text="What you send vs what XR1 B receives (us)")
            self.hs_box.configure(text="Keyboard handset (Mode 2, like the RadioMaster Pocket)")
            for canvas in (self.hc, self.cc):
                canvas.itemconfigure("kb_only", state="normal")
            self.notify(f"Keyboard mode ({why}): the keyboard flies XR1 A -> XR1 B again.", "ok")
            self.packet_row("MSG", info="source: keyboard -> Teensy -> XR1 A")
        self.last_recv_row = None

    def auto_source(self, now: float):
        """XR1 A gone but XR1 B receiving: it's the real Pocket. Switch once, on our own."""
        if self.pocket_auto_done or self.pocket() or not self.ready():
            return
        lk = self.state.link if now - self.state.link_at < 2 else {}
        b_fresh = self.state.rx_at and now - self.state.rx_at < 1 and 0 <= self.state.rx_age_ms < 300
        if lk and lk.get("tx_age_ms", -1) < 0 and lk.get("bytes_a", 0) == 0 and b_fresh:
            self.no_a_since = self.no_a_since or now
            if now - self.no_a_since > 3:
                self.pocket_auto_done = True
                self.set_source("pocket", "XR1 A isn't connected but XR1 B is receiving")
        else:
            self.no_a_since = 0.0

    def send_rc(self):
        if self.pocket():
            return
        if self.ready():
            self.send(self.hs.rc_line())

    def send_up(self, text: str | None = None):
        if self.rust():
            self.need_connection("Send up")  # explains: C++ test bench only
            return
        if self.pocket():
            self.notify("Send up goes out through XR1 A, which isn't used in Pocket mode. (Send down still goes "
                        "out through XR1 B to the Pocket.)", "warn")
            return
        from_entry = text is None
        text = (self.msg_entry.get() if from_entry else text).strip()
        if not text:
            self.notify("Send up: type a message in the box first.", "warn")
            return
        if self.need_connection("Send up"):
            self.send("up " + text[:48])
            self.notify(f"Sent '{text[:48]}' up to the receiver; waiting for it to arrive (usually < 1 s)...")
            if from_entry:
                self.msg_entry.delete(0, "end")
                self.fly_focus()

    def send_down(self):
        text = self.msg_entry.get().strip()
        if not text:
            self.notify("Send down: type a message in the box first.", "warn")
            return
        if self.need_connection("Send down"):
            self.send("down " + text[:48])
            self.notify(f"Sent '{text[:48]}' down to the transmitter; waiting for it to arrive...")
            self.msg_entry.delete(0, "end")
            self.fly_focus()

    def ping(self, quiet: bool = False):
        if self.pocket():
            if not quiet:
                self.notify("Ping goes out through XR1 A, which isn't used in Pocket mode.", "warn")
            return
        if quiet:
            if self.ready():
                self.send("ping")
            return
        if self.need_connection("Ping"):
            self.send("ping")
            self.notify("Ping sent up; waiting for the pong to come back down...")

    def console_cmd(self, text: str):
        """Any firmware with a console takes these: the test bench, the Rust flight firmware, a bench_* one."""
        if not self.answering():
            self.need_connection(f"'{text}'")  # says why not
            return
        self.send(text)
        self.console_line(f"> {text}", force=True)
        self.notify(f"Sent '{text}' to the board; its reply shows in the Console tab.")

    def send_console_entry(self):
        text = self.cmd_entry.get().strip()
        if text:
            self.console_cmd(text)
            self.cmd_entry.delete(0, "end")

    def restart_sensor(self, stream: str):
        if self.rust() or self.need_bench(f"Restart {stream}"):
            now = time.monotonic()
            _, hd = self.health_of(stream, now)
            errs = hd.get("errors") if hd else None
            self.restarts[stream] = {"at": now, "errors0": errs if isinstance(errs, float) else 0.0, "done": False}
            self.send(f"restart {stream}")
            self.notify(f"Restarting the {self.sensor_title(stream)}: the board resets it and sets it up again. "
                        "Result in ~3 s (the error count here starts again from 0).")

    @staticmethod
    def sensor_title(stream: str) -> str:
        return next((t for s, t, _ in SENSORS if s == stream), stream)

    def check_restart(self, stream: str, r: dict, now: float):
        """~3 s after a restart click: did the data pause (the sensor really reset) and come back?"""
        r["done"] = True
        title = self.sensor_title(stream)
        rows = [(t, d) for t, d in self.sensors.history.get(stream, ()) if t >= r["at"] - 1.0]
        after = [d for t, d in rows if t > r["at"] + 0.05]
        _, hd = self.health_of(stream, now)
        rate = float(hd.get("rate_hz", 0)) if hd else 0.0
        errs = hd.get("errors") if hd else None
        new = max(0.0, errs - r["errors0"]) if isinstance(errs, float) else 0.0
        if not after:
            self.notify(f"{title} restart: no data since the restart. Check its wiring and power; "
                        "it keeps retrying by itself.", "error")
            return
        key = "t_us" if "t_us" in after[-1] else "t_ms" if "t_ms" in after[-1] else None
        scale = 1e-6 if key == "t_us" else 1e-3
        stamps = [d[key] * scale for _, d in rows if key and isinstance(d.get(key), float)]
        gap = max((b - a for a, b in zip(stamps, stamps[1:])), default=0.0)
        period = 1.0 / EXPECTED_HZ.get(stream, 10)
        tail = f"now {rate:g} Hz, {new:.0f} new error{'s' if new != 1 else ''}"
        if gap >= 3 * period:
            self.notify(f"{title} restarted OK: data paused {gap * 1000:.0f} ms while it reset, {tail}.",
                        "ok" if not new else "warn")
        else:
            self.notify(f"{title} restart done, data didn't pause (this firmware only re-sent its settings); "
                        f"{tail}.", "ok" if not new else "warn")

    def mean_recent(self, stream: str, field: str, now: float, window: float) -> float | None:
        vals = [d.get(field) for t, d in self.sensors.history.get(stream, ()) if t >= now - window]
        vals = [v for v in vals if isinstance(v, float)]
        return sum(vals) / len(vals) if vals else None

    def zero_altitude(self):
        now = time.monotonic()
        p = self.mean_recent("baro", "pressure_pa", now, 1.0)
        if p is None:
            self.notify("Zero height: no barometer data in the last second.", "warn")
            return
        self.baro_ref = p
        self.notify(f"Height zeroed at {p:.1f} Pa (average of the last second). Lift the board ~1 m: it should "
                    "read about +1 m.", "ok")

    # ================================================================ upload
    def upload(self, kind: str = "cpp"):
        """kind "cpp": the C++ test bench sketch. "rust": the Rust flight firmware (repo root, env flight)."""
        if self.uploading:
            self.notify("Upload already running, please wait for it to finish.", "warn")
            return
        pio = pio_command()
        if not pio:
            self.notify("Upload: PlatformIO not found. Install it: .venv\\Scripts\\pip install platformio "
                        "(see rust/README.md, Setup).", "error")
            return
        if self.sd_recording:
            self.sd_send("sd rec stop")
        self.uploading = True
        self.disconnect()
        self.next_connect = float("inf")
        self.upload_errors = []
        if kind == "rust":
            self.notify("Building + uploading the Rust flight firmware (cargo build, 1-3 min the first time)... "
                        "the board disconnects during this. It sends pulses on servo outputs 1 to 4 right after boot "
                        "(throttle at 1000 us). The outputs haven't been tested with a servo or an ESC: leave the "
                        "servo pins empty.", "info")
        else:
            self.notify("Building + uploading the test bench firmware (about 40 s, first time longer)... "
                        "the board disconnects during this.", "info")
        threading.Thread(target=self.upload_worker, args=(pio, kind), daemon=True).start()

    def upload_worker(self, pio: list[str], kind: str = "cpp"):
        code = -1
        try:
            if kind == "rust":
                cmd, cwd = [*pio, "run", "-e", "flight", "-t", "upload"], ROOT
            else:
                cmd, cwd = [*pio, "run", "-t", "upload"], SKETCH
            env = dict(os.environ)
            cargo_bin = Path.home() / ".cargo" / "bin"  # the Rust build runs cargo from PlatformIO
            env["PATH"] = str(cargo_bin) + os.pathsep + env.get("PATH", "")
            self.lines.put(f"#upload,> pio {' '.join(cmd[len(pio):])}  (in {cwd})")
            proc = subprocess.Popen(cmd, cwd=cwd, stdout=subprocess.PIPE, env=env,
                                    stderr=subprocess.STDOUT, text=True, errors="replace")
            self.log_dir.mkdir(parents=True, exist_ok=True)
            with (self.log_dir / "upload.log").open("a", encoding="utf-8") as log:
                for line in proc.stdout:
                    log.write(line)
                    self.lines.put("#upload," + line.rstrip())
                code = proc.wait()
                log.write(f"exit {code}\n")
        except Exception as e:  # pio missing / not startable
            self.lines.put(f"#upload,error: {e}")
        self.lines.put(f"#upload_done,{code}")

    # ================================================================ main loop
    def tick(self):
        now = time.monotonic()
        try:
            self._tick(now)
        except Exception:
            self.report_error(traceback.format_exc())
        finally:
            self.root.after(20, self.tick)

    def _tick(self, now: float):
        dt = min(0.1, now - self.last_tick)
        self.last_tick = now
        self.hs.tick(dt)
        if self.link is None and not self.uploading and now >= self.next_connect:
            self.next_connect = now + 1.5
            self.connect()
        if self.link and not self.answering() and now >= self.next_hello and not self.sd_speed_running:
            self.next_hello = now + 1.0
            self.send("hello")
        if self.ready() and self.next_rc <= now:
            self.next_rc = now + 1 / RC_HZ
            self.send_rc()
        self.check_timeouts(now)
        self.handle_lines(now)
        self.auto_source(now)
        self.log_channels(now)
        self.draw(now)

    def check_timeouts(self, now: float):
        if self.answering() and self.sensors.unknown and now - self.last_schema_request > 3:
            self.last_schema_request = now
            self.send("schema")
        if self.link and not self.answering() and not self.hello_warned and now - self.connected_at > 4:
            self.hello_warned = True
            self.notify(f"Connected to {self.port_var.get()}, but no answer from the test bench firmware after 4 s. "
                        "The board is probably running other firmware: click 'Upload firmware'.", "warn")
        for m in self.state.pending(now, after_s=8):
            key = (m.direction, m.seq)
            if key not in self.warned:
                self.warned.add(key)
                self.notify(f"{m.direction} message #{m.seq} '{m.text}' not delivered after 8 s: is the link up "
                            "(Radio dot green)? Telemetry can be slow; it may still arrive.", "warn")
        if self.fw_check_at and now >= self.fw_check_at and self.ready():
            self.fw_check_at = 0.0
            # every current test bench build prints a "sdrec" field list; older ones don't
            if self.state.hello.startswith("test_bench") and "health" in self.sensors.schemas:
                self.set_outdated("sdrec" not in self.sensors.schemas)
            elif self.state.hello.startswith("test_bench"):
                self.fw_check_at = now + 2.0  # field lists not in yet: look again
        for stream, r in list(self.restarts.items()):
            if not r["done"] and now - r["at"] > 3.0:
                self.check_restart(stream, r, now)
        if self.sd_speed_running and now - self.sd_speed_started > 40:
            self.sd_speed_running = False
            self.notify("SD speed test: no answer after 40 s (board busy or disconnected?)", "error")
        if self.sd_read and now - self.sd_read["started"] > 20:
            self.sd_read = None
            self.notify("SD read: the file stopped arriving after 20 s.", "error")

    def handle_lines(self, now: float):
        for _ in range(2000):
            try:
                line = self.lines.get_nowait()
            except queue.Empty:
                break
            try:
                self.handle_line(line, now)
            except Exception:
                self.report_error(f"while handling line {line!r}:\n" + traceback.format_exc())

    def handle_line(self, line: str | None, now: float):
        if line is None:
            if self.link is None:
                return  # already disconnected on purpose
            self.disconnect()
            self.next_connect = now + 1.0
            self.msg("board disconnected; reconnecting...", "bad")
            if not self.uploading:
                self.notify("Board disconnected (USB unplugged or reset). Reconnecting...", "warn")
            return
        if line.startswith("#upload,"):
            text = line[8:]
            self.console_line(text, force=True)
            low = text.lower()
            if "error" in low or "failed" in low:
                self.upload_errors.append(text.strip())
            if text.startswith(("Compiling", "Linking", "Building", "Uploading", "Teensy upload", "Programming")):
                self.notify("Upload: " + text.strip()[:110], "info")
            return
        if line.startswith("#upload_done,"):  # (Pocket mode survives uploads)
            self.uploading = False
            if line.endswith(",0"):
                self.notify("Upload OK. Reconnecting to the board...", "ok")
            else:
                last = self.upload_errors[-1] if self.upload_errors else "see the Console tab"
                self.notify(f"Upload FAILED: {last[:140]}. Full log in {self.log_dir / 'upload.log'}", "error")
            self.next_connect = now + 2.0
            return
        self.lines_seen += 1
        self.write_log(line)
        self.sensors.feed(line, now)
        self.console_line(line)
        if line.startswith("#sd") or (self.sd_speed_running and not self.is_stream(line)):
            self.sd_line(line, now)
            if line.startswith("#sd,"):
                return
        was_ready = self.ready()
        before = len(self.state.events)
        self.state.handle(line, now)
        for ev in self.state.events[before:]:
            if ev.startswith("handset screen"):
                continue
            self.msg(ev, "down" if ev.startswith("transmitter") else "up" if ev.startswith(("receiver", "ping"))
                     else "dim")
        del self.state.events[:]
        head = line.split(",", 1)[0]
        if head == "#mode":
            self.ctrl_mode = line.split(",")[-1]
            self.packet_row("MSG", info=f"controller -> {self.ctrl_mode}")
        if head in ("#sent", "#msg", "#ping", "#tx", "#failsafe", "#error", "#warn"):
            self.packet_row("ERR" if head in ("#error", "#warn") else "MSG", info=line[1:])
        if head == "#link":
            lk = self.state.link
            if lk:
                self.link_hist.append((now, lk.get("up_lq", 0), lk.get("down_lq", 0), lk.get("up_rssi1", 0),
                                       lk.get("down_rssi", 0)))
                if now - self.last_link_row > 2:
                    self.last_link_row = now
                    self.packet_row("LINK", info=f"uplink LQ {lk.get('up_lq')}% RSSI {lk.get('up_rssi1')} dBm | "
                                                 f"telemetry LQ {lk.get('down_lq')}% | RC frames sent "
                                                 f"{lk.get('rc_sent')} recv {lk.get('rc_received')} | bad CRC "
                                                 f"{lk.get('bad_crc_a')}/{lk.get('bad_crc_b')}")
        if line.startswith("#error,unknown command") and now - self.last_sd_cmd_at < 2 and not self.rust():
            self.set_outdated(True)  # an "sd ..." command the firmware doesn't know
        elif line.startswith("#ok") or line.startswith("#error"):
            self.notify("Board replied: " + line[1:], "ok" if line.startswith("#ok") else "error")
        if head == "#tx":
            if self.pocket():
                self.notify("Pocket mode: the Teensy stopped driving XR1 A, so only the RadioMaster Pocket flies "
                            "XR1 B.", "ok")
            else:
                self.notify("RC output to XR1 A is now " + ("ON" if line.endswith("1") else
                                                            "OFF (the link will drop)"), "ok")
        if head == "#msg":
            kind, seq, ms, text = (line[5:].split(",", 3) + ["", "", ""])[:4]
            where = {"up": "Receiver got", "down": "Transmitter got", "reply": "Reply arrived:"}.get(kind)
            if where:
                self.notify(f"{where} '{text}' after {ms} ms", "ok")
        if head == "#ping":
            parts = line.split(",")
            if len(parts) >= 5:
                self.notify(f"Pong: {parts[2]} ms up + {parts[3]} ms down = {parts[4]} ms round trip", "ok")
        if head == "#sent":
            kind, seq, *rest = (line[6:].split(",", 2) + ["", ""])[:3]
            arrow = {"up": "handset -> receiver", "down": "receiver -> handset", "ping": "ping"}.get(kind, kind)
            self.msg(f"sent #{seq} {arrow}: {rest[0] if rest else ''}", "dim")
        if head == "#rx":
            self.check_switch_latency(now)
        if self.rust():
            self.rust_line(head, line, now)
        if not was_ready and self.ready():
            self.notify(f"Connected to {self.port_var.get()}: {self.state.hello.split(',')[0]} firmware is running.",
                        "ok")
            self.msg(f"firmware answered ({self.state.hello})", "dim")
            if self.state.hello.startswith("radio_lab"):
                self.msg("radio-only firmware: click 'Upload firmware' for sensors + SD", "bad")
            if self.pocket():
                self.send("tx off")
            else:
                self.send_tx_state(quiet=True)
            self.send("schema")  # field lists for the data streams (printed only at boot otherwise)
            self.last_schema_request = now
            self.fw_check_at = now + 3.0
            if self.tabs.select() == str(self.sd_tab):
                self.sd_first_visit()

    def rust_line(self, head: str, line: str, now: float):
        if not self.rust_announced:
            self.rust_announced = True
            self.notify(f"Connected to {self.port_var.get()}: the Rust flight firmware is running "
                        f"({self.state.hello.split(',')[-1]}). Sensors, update rates and SD logging work here; "
                        "the Radio tab shows MAVLink RC from XR1 B.", "ok")
            self.msg(f"Rust flight firmware answered ({self.state.hello})", "dim")
            self.msg("radio: Rust reads MAVLink (460800) from XR1 B, not CRSF", "dim")
            if not self.pocket():
                self.set_source("pocket", "Rust firmware: sticks can only come from the Pocket")
            self.send("schema")
            self.last_schema_request = now
            self.send("sd status")
        if head == "rc":
            d = self.sensors.latest.get("rc", (0, {}))[1]
            chans = [int(d.get(f"ch{i}", 0) or 0) if isinstance(d.get(f"ch{i}"), float) else 0
                     for i in range(1, 9)]
            st = self.state
            st.rx_us = chans + [0] * (len(st.rx_us) - 8)
            st.rx_age_ms, st.rx_at = 0, now
        elif head == "#sd_diag":
            self.rust_sd_diag = line.split(",", 1)[1] if "," in line else ""
        elif head == "#sd_file":
            self.rust_sd_file = line.split(",")[-1]
        elif head == "#sd_result":
            p = line.split(",")  # #sd_result,t_us,action,ok,...
            if len(p) >= 4:
                action, ok = p[2], p[3] == "1"
                info = {"action": action, "ok": ok, "at": now, "file": p[-1] if action != "status" else p[4]}
                if action == "verify" and len(p) >= 6:
                    info["bytes"] = int(p[4]) if p[4].isdigit() else 0
                if action == "status" and len(p) >= 6:
                    self.rust_logging = p[5] == "1"
                elif action in ("start", "stop"):
                    self.rust_logging = action == "start" and ok
                self.rust_sd = info
                if info.get("file"):
                    self.rust_sd_file = info["file"]
                if action == "status" and not self.rust_logging:
                    self.notify(f"SD (Rust): logging is stopped (last file {info.get('file', '?')}). "
                                "Click 'Start new log' to open a new one.", "warn")
                else:
                    words = {"start": "started a new log", "stop": "stopped logging and closed",
                             "verify": "read back and checked", "status": "is logging to" if ok else
                             "card problem, can't write"}
                    extra = f" ({info['bytes']} bytes)" if action == "verify" and ok else ""
                    self.notify(f"SD (Rust): {'OK' if ok else 'FAILED'}, {words.get(action, action)} "
                                f"{info.get('file', '')}{extra}", "ok" if ok else "error")
                if action == "stop" and ok:
                    self.sd_send("sd verify")  # read the closed file back off the card

    def rust_sd_new_errors(self, now: float, window: float = 10.0) -> float:
        """SD errors in the last few seconds. The firmware's counter is a running total since boot
        (every failed start while the card was out counts), so only an increase is a problem."""
        hist = [d for t, d in self.sensors.history.get("sd", ()) if t >= now - window]
        vals = [d.get("errors") for d in hist if isinstance(d.get("errors"), float)]
        return vals[-1] - vals[0] if len(vals) >= 2 else 0.0

    def rust_radio_state(self, now: float) -> tuple[str, str]:
        rc_fresh = self.state.rx_at and now - self.state.rx_at < 1
        r = self.latest("radio", now, 3.0)
        if rc_fresh:
            return "ok", "MAVLink RC from XR1 B"
        if r and r.get("rx_msgs", 0):
            return "partly", "MAVLink messages arriving, but no RC channels"
        return "fault", "no MAVLink at XR1 B"

    def is_stream(self, line: str) -> bool:
        head = line.split(",", 1)[0]
        return head in ("#rx", "#link", "#fm", "#fc", "#mode", "#other", "health") or head in self.sensors.schemas

    def check_switch_latency(self, now: float):
        for ch, (t, target) in list(self.switch_sent_at.items()):
            got = self.state.rx_us[ch - 1]
            if abs(got - target) <= 40:
                self.switch_latency = f"last switch (ch{ch}) reached the receiver after ~{(now - t) * 1000:.0f} ms"
                del self.switch_sent_at[ch]
            elif now - t > 3:
                self.switch_latency = f"ch{ch} switch NOT seen at the receiver after 3 s (got {got} us)"
                del self.switch_sent_at[ch]

    # ================================================================ logs
    def write_log(self, line: str):
        try:
            if self.log_file is None:
                self.log_dir.mkdir(parents=True, exist_ok=True)
                self.log_file = (self.log_dir / "serial.log").open("a", encoding="utf-8")
            if not line.startswith(("#rx,", "#sd,data,", "#sd,hex,")):  # 20 Hz channel lines would swamp it
                self.log_file.write(f"{time.strftime('%H:%M:%S')} {line}\n")
            if time.monotonic() - getattr(self, "_last_flush", 0) > 2:
                self._last_flush = time.monotonic()
                self.log_file.flush()
        except OSError:
            pass

    def console_line(self, line: str, force: bool = False):
        if not force:
            if not line.startswith("#") and not self.show_data.get():
                return
            if line.startswith(("#rx,", "#link,", "#sd,data,", "#sd,hex,", "#sd,entry,", "#other,")):
                return
        t = self.console_text
        t.configure(state="normal")
        t.insert("end", line + "\n")
        if int(t.index("end").split(".")[0]) > 3000:
            t.delete("1.0", "1000.0")
        t.configure(state="disabled")
        t.see("end")

    def msg(self, text: str, tag: str = ""):
        t = self.msg_log
        t.configure(state="normal")
        t.insert("end", f"{time.strftime('%H:%M:%S')}  {text}\n", tag)
        if int(t.index("end").split(".")[0]) > 400:
            t.delete("1.0", "100.0")
        t.configure(state="disabled")
        t.see("end")

    def packet_row(self, kind: str, ch: list[int] | None = None, info: str = ""):
        """One row in the packet log (and packets.csv)."""
        stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        values = [str(v) for v in (ch or [])[:10]] + [""] * (10 - len((ch or [])[:10]))
        try:
            if self.packet_csv is None:
                self.log_dir.mkdir(parents=True, exist_ok=True)
                new = not (self.log_dir / "packets.csv").exists()
                self.packet_csv = (self.log_dir / "packets.csv").open("a", encoding="utf-8")
                if new:
                    self.packet_csv.write("time,what,ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8,ch9,ch10,info\n")
            self.packet_csv.write(",".join([stamp, kind] + values + [info.replace(",", ";")]) + "\n")
            if time.monotonic() - getattr(self, "_csv_flush", 0) > 2:
                self._csv_flush = time.monotonic()
                self.packet_csv.flush()
        except OSError:
            pass
        var = self.show_kinds.get(kind if kind in self.show_kinds else "MSG")
        if self.packets_paused.get() or (var is not None and not var.get()):
            return
        tree = self.packet_tree
        tree.insert("", "end", values=[stamp, kind] + values + [info], tags=(kind,))
        children = tree.get_children()
        if len(children) > 3000:
            tree.delete(*children[:500])
        tree.yview_moveto(1.0)

    def log_channels(self, now: float):
        """SENT/RECV rows whenever the values change (at most 20 per second), else every 2 s."""
        if not (self.ready() or self.rust()):
            return
        if self.pocket() or self.rust():
            self.log_pocket(now)
            return
        sent = self.hs.channels()[:10]
        self.sent_history.append((now, sent))
        while self.sent_history and now - self.sent_history[0][0] > 0.6:
            self.sent_history.popleft()
        if sent != self.last_sent_row and now - self.last_sent_row_at >= 0.05 or now - self.last_sent_row_at > 2:
            self.last_sent_row, self.last_sent_row_at = sent, now
            keys = ", ".join(sorted(self.key_name(k) for k in self.hs.held)) or "none"
            self.packet_row("SENT", sent, f"PC -> Teensy -> XR1 A   (keys held: {keys})")
        st = self.state
        if st.rx_at and now - st.rx_at < 1:
            recv = st.rx_us[:10]
            changed = self.last_recv_row is None or any(abs(a - b) > 3 for a, b in zip(recv, self.last_recv_row))
            if changed and now - self.last_recv_row_at >= 0.05 or now - self.last_recv_row_at > 2:
                self.last_recv_row, self.last_recv_row_at = recv, now
                # which recently sent set does this match? (the radio adds a few ms of delay)
                best = min(((max(abs(a - b) for a, b in zip(recv, old)), now - t) for t, old in self.sent_history),
                           default=(9999, 0))
                if best[0] <= 20:
                    note = f"matches what was sent {best[1] * 1000:.0f} ms earlier (within {best[0]} us)"
                else:
                    note = f"NO MATCH with anything sent in the last 0.6 s (closest is {best[0]} us off)"
                self.packet_row("RECV" if best[0] <= 20 else "ERR", recv, f"XR1 B -> Teensy: {note}")

    def log_pocket(self, now: float):
        """RECV rows straight from the Pocket (nothing to compare against)."""
        st = self.state
        if not (st.rx_at and now - st.rx_at < 1 and 0 <= st.rx_age_ms < 500):
            return
        recv = st.rx_us[:10]
        old = self.last_recv_row
        changed = old is None or any(abs(a - b) > 3 for a, b in zip(recv, old))
        if changed and now - self.last_recv_row_at >= 0.05 or now - self.last_recv_row_at > 2:
            moved = [] if old is None else [f"{CHANNEL_NAMES[i]} {old[i]}->{recv[i]}"
                                             for i in range(8 if self.rust() else 10) if abs(recv[i] - old[i]) > 3]
            self.last_recv_row, self.last_recv_row_at = recv, now
            path = "Pocket -> XR1 B -> Teensy (MAVLink, Rust)" if self.rust() else "Pocket -> XR1 B -> Teensy"
            info = path + (": " + ", ".join(moved) if moved else " (no change)")
            self.packet_row("RECV", recv[:8] if self.rust() else recv, info)

    # ================================================================ SD card
    def tab_changed(self):
        if self.tabs.select() == str(self.sd_tab):
            self.sd_first_visit()
        self.next_slow_draw = 0.0

    def sd_first_visit(self):
        if self.sd_visited or not self.ready() or not self.state.hello.startswith("test_bench") or self.fw_outdated:
            return
        self.sd_visited = True
        self.sd_send("sd info")
        self.sd_list("/")

    def rust_sd_only(self, what: str) -> bool:
        """True (and explains) when the Rust firmware is on the board and this SD action is C++-only."""
        if not self.rust():
            return False
        self.notify(f"{what}: not in the Rust flight firmware. It logs everything to LOGnnnn.CSV by itself; "
                    "use 'Check card' and 'Stop logging' / 'Start new log' here, or "
                    "tools\\run\\sd_logger_test.bat for the speed test.", "warn")
        return True

    def sd_check(self):
        if self.rust():
            self.sd_send("sd status")
            self.notify("SD (Rust): asking the logger which file it writes and whether the card is OK...")
            return
        if self.need_bench("Check card"):
            self.sd_visited = True
            self.sd_send("sd info")
            self.sd_list("/")
            self.notify("SD: checking the card (mount, size, free space) and listing its files...")

    def sd_list(self, path: str):
        tree = self.sd_tree
        if path == "/" and not tree.exists("/"):
            tree.insert("", "end", iid="/", text="/ (card root)", open=True, tags=("dir",))
        if tree.exists(path):
            tree.delete(*tree.get_children(path))
        self.sd_loaded.discard(path)
        self.sd_send(f"sd ls {path}")

    def sd_send(self, cmd: str):
        self.last_sd_cmd_at = time.monotonic()
        self.send(cmd)

    def sd_relist_bench(self):
        self.sd_list("/BENCH" if self.sd_tree.exists("/BENCH") else "/")

    def sd_refresh(self):
        if self.rust_sd_only("Refresh files") or not self.need_bench("Refresh files"):
            return
        opened = [i for i in self.sd_loaded if self.sd_tree.exists(i) and self.sd_tree.item(i, "open")] or ["/"]
        for path in sorted(opened, key=len):
            self.sd_list(path)
        self.notify("SD: listing the card again...")

    def sd_open_folder(self):
        sel = self.sd_tree.focus()
        if sel and sel not in self.sd_loaded and "d" in self.sd_tree.item(sel, "tags") and self.ready():
            self.sd_list(sel)

    def sd_selected_file(self) -> str | None:
        sel = self.sd_tree.focus() or (self.sd_tree.selection() or [None])[0]
        if not sel or sel == "/" or sel.endswith("/...") or "dir" in self.sd_tree.item(sel, "tags"):
            return None
        return sel

    def sd_read_selected(self, quiet: bool = False):
        if self.rust_sd_only("Read file"):
            return
        path = self.sd_selected_file()
        if not path:
            if not quiet:
                self.notify("Read: click a file in the list first (folders open with the arrow).", "warn")
            return
        self.sd_read_file(path)

    def sd_read_file(self, path: str):
        if not self.need_bench("Read file"):
            return
        self.sd_read = {"path": path, "lines": [], "started": time.monotonic(), "size": 0, "kind": "text"}
        self.sd_send(f"sd read {path}")
        self.notify(f"SD: reading {path} back from the card...")

    def sd_delete_selected(self):
        if self.rust_sd_only("Delete file"):
            return
        path = self.sd_selected_file()
        if not path or not path.startswith("/BENCH/"):
            self.notify("Delete: only files the test bench made (green, in /BENCH) can be deleted.", "warn")
            return
        if not self.need_bench("Delete file"):
            return
        if not messagebox.askyesno("Delete from the SD card?", f"Delete {path} from the card?", parent=self.root):
            self.fly_focus()
            return
        self.fly_focus()
        self.sd_send(f"sd rm {path.split('/')[-1]}")

    def sd_write(self):
        if self.rust_sd_only("Write to SD"):
            return
        name = self.sd_name.get().strip().upper() or "NOTES.TXT"
        text = self.sd_text_entry.get().strip()
        if not text:
            self.notify("Write: type some text first.", "warn")
            return
        if not self.need_bench("Write to SD"):
            return
        self.sd_verify = (f"/BENCH/{name}", text[:120])
        self.sd_send(f"sd write {name} {text[:120]}")
        self.sd_write_label.configure(text=f"writing to /BENCH/{name}...", fg=FG)
        self.notify(f"SD: appending a line to /BENCH/{name}...")
        self.fly_focus()

    def sd_rec_toggle(self):
        if self.rust():
            logging = self.rust_logging
            self.sd_send("sd stop" if logging else "sd start")
            self.notify("SD (Rust): " + ("closing the log file (then reading it back to check it)..." if logging
                                        else "starting a new LOGnnnn.CSV..."))
            return
        if not self.need_bench("Record to SD"):
            return
        if self.sd_recording:
            self.sd_send("sd rec stop")
            self.notify("SD: stopping the recording...")
        else:
            self.sd_send("sd rec start")
            self.notify("SD: starting a recording...")

    def sd_speed_test(self):
        if self.rust_sd_only("SD speed test") or not self.need_bench("SD speed test"):
            return
        if self.sd_recording:
            self.notify("SD speed test: stop the recording first.", "warn")
            return
        self.sd_speed = {"running": True}
        self.sd_speed_running = True
        self.sd_speed_started = time.monotonic()
        self.sd_view_set("speed test output", "")
        self.send("sdtest")
        self.notify("SD speed test running (writes 1 MiB to /TEENSYCK, reads it back, deletes it; the radio "
                    "pauses for a few seconds)...")

    def sd_view_set(self, header: str, text: str, append: bool = False):
        self.sd_view_label.configure(text=header, fg=FG)
        v = self.sd_view
        v.configure(state="normal")
        if not append:
            v.delete("1.0", "end")
        v.insert("end", text)
        v.configure(state="disabled")
        if append:
            v.see("end")

    def sd_line(self, line: str, now: float):
        p = line.split(",")
        if self.sd_speed_running and not line.startswith("#sd,"):
            self.sd_view_set("speed test output", line + "\n", append=True)
            if line.startswith("#sdcheck,sdio,PASS"):
                d = kv(p[3:])
                vals = []
                for k in ("write_kBps", "read_kBps"):
                    try:
                        v = float(d.get(k, 0))
                    except ValueError:
                        v = 0.0
                    vals.append(v if math.isfinite(v) else 0.0)
                self.sd_speed.update(write=vals[0], read=vals[1])
            if line.startswith("#sdcheck,result,"):
                result = p[2]
                self.sd_speed_running = False
                self.sd_speed["result"] = result
                self.sd_speed["running"] = False
                self.sd_status = {"PASS": "ok", "SPI_ONLY": "spi"}.get(result, "fail")
                text, level = {"PASS": ("PASS: 1 MiB written, read back and verified", "ok"),
                               "SPI_ONLY": ("card answers in SPI mode only: unplug USB + bench supply 5 s", "warn"),
                               "NO_CARD": ("no card found (not inserted or not seated)", "error")}.get(
                                   result, (result, "error"))
                self.notify("SD speed test: " + text, level)
            return
        if len(p) < 3:
            return
        cmd, what = p[1], p[2]
        if what == "fail":
            reason = ",".join(p[3:])
            self.sd_error = reason
            if cmd in ("info", "ls", "read") and ("no answer" in reason or "SPI mode" in reason
                                                  or "filesystem" in reason):
                self.sd_status = "spi" if "SPI" in reason else "fail"
            if cmd == "write":
                self.sd_write_label.configure(text=f"write failed: {reason}", fg=BAD)
                self.sd_verify = None
            if cmd == "read":
                self.sd_read = None
            self.notify(f"SD {cmd}: {reason}", "error")
            return
        if cmd == "info" and what == "ok":
            self.sd_info = kv(p[3:])
            self.sd_error = ""
            self.sd_status = "ok"
            self.notify(f"SD card OK: {self.sd_info.get('fs')} {self.sd_info.get('size_mb')} MB, "
                        f"{self.sd_info.get('free_mb')} MB free.", "ok")
        elif cmd == "entry" and len(p) >= 6:
            parent, size, typ, name = p[2], p[3], p[4], ",".join(p[5:])
            self.sd_add_entry(parent, name, int(size) if size.isdigit() else 0, typ == "d")
        elif cmd == "ls" and what == "end":
            path = p[3] if len(p) > 3 else "/"
            self.sd_loaded.add(path)
            if self.sd_tree.exists(path):
                self.sd_tree.item(path, open=True)
                if not self.sd_tree.get_children(path):
                    self.sd_tree.insert(path, "end", iid=path.rstrip("/") + "/...", text="(empty)")
            if path == "/" and self.sd_tree.exists("/BENCH") and "/BENCH" not in self.sd_loaded:
                self.sd_list("/BENCH")  # show the test bench's own files straight away
        elif cmd == "write" and what == "ok" and len(p) >= 7:
            path, nbytes, size, us = p[3], p[4], p[5], p[6]
            self.sd_write_label.configure(
                text=f"wrote {nbytes} bytes to {path} in {int(us) / 1000:.1f} ms (file is now {size} bytes); "
                     "reading it back...", fg=FG)
            self.sd_read_file(path)
            self.sd_relist_bench()
        elif cmd == "read":
            self.sd_read_event(p, line, now)
        elif cmd in ("data", "hex") and self.sd_read is not None:
            self.sd_read["lines"].append(line[len("#sd,data,"):] if cmd == "data" else f"{p[2]}: {p[3]}")
        elif cmd == "rm" and what == "ok":
            self.notify(f"SD: deleted {p[3]}.", "ok")
            self.sd_relist_bench()
        elif cmd == "rec":
            if what == "started":
                self.sd_recording = p[3]
                self.sd_graph_mode = "rec"
                self.sensors.history["sdrec"].clear()
                self.rec_btn.configure(text="Stop recording")
                self.notify(f"SD: recording to {p[3]} (20 lines/s). Move the board around, then Stop.", "ok")
            elif what == "stopped":
                self.sd_recording = ""
                self.rec_btn.configure(text="Start recording")
                if len(p) >= 7 and p[3] != "none":
                    path, nlines, nbytes, max_us = p[3], p[4], p[5], p[6]
                    self.rec_label.configure(text=f"saved {path}: {nlines} lines, {int(nbytes) / 1024:.1f} KB, "
                                                  f"slowest write {int(max_us) / 1000:.1f} ms", fg=GOOD)
                    self.notify(f"SD: recording saved ({nlines} lines). Reading it back off the card to plot it...",
                                "ok")
                    self.sd_read_file(path)
                    self.sd_relist_bench()

    def sd_add_entry(self, parent: str, name: str, size: int, is_dir: bool):
        tree = self.sd_tree
        if parent == "/" and not tree.exists("/"):
            tree.insert("", "end", iid="/", text="/ (card root)", open=True, tags=("dir",))
        if not tree.exists(parent):
            return
        path = (parent.rstrip("/") + "/" + name)
        if tree.exists(path):
            return
        ours = path.startswith("/BENCH")
        tags = ("dir", "d") if is_dir else (("ours",) if ours else ())
        if is_dir and ours:
            tags = ("dir", "d", "ours")
        size_text = "" if is_dir else (f"{size} B" if size < 10240 else f"{size / 1024:.0f} KB" if size < 10485760
                                       else f"{size / 1048576:.1f} MB")
        tree.insert(parent, "end", iid=path, text=name + ("/" if is_dir else ""), values=(size_text,), tags=tags)
        if is_dir:
            tree.insert(path, "end", iid=path + "/...", text="...")  # placeholder so it can open

    def sd_read_event(self, p: list[str], line: str, now: float):
        what = p[2]
        if what == "begin" and len(p) >= 6:
            if self.sd_read is None or self.sd_read.get("path") != p[3]:
                self.sd_read = {"path": p[3], "lines": [], "started": now}
            self.sd_read.update(size=int(p[4]) if p[4].isdigit() else 0, kind=p[5], lines=[])
        elif what == "end" and self.sd_read is not None and len(p) >= 7:
            r, self.sd_read = self.sd_read, None
            nbytes, ms, trunc = p[4], p[5], p[6]
            header = (f"{r['path']}   {r['size']} bytes on the card, read back {nbytes} bytes in {ms} ms"
                      + ("   (only the start is shown)" if trunc == "1" else "")
                      + ("   binary file: first 512 bytes in hex" if r.get("kind") == "binary" else ""))
            lines = r["lines"]
            shown = lines[:3000]
            self.sd_view_set(header, "\n".join(shown) + ("\n..." if len(lines) > 3000 else "") + "\n")
            self.sd_view.see("1.0")
            self.notify(f"SD: read {r['path']} back ({nbytes} bytes in {ms} ms).", "ok")
            if self.sd_verify and self.sd_verify[0] == r["path"]:
                expect = self.sd_verify[1]
                self.sd_verify = None
                if lines and lines[-1] == expect:
                    self.sd_write_label.configure(text=self.sd_write_label.cget("text").replace(
                        "reading it back...", "read back: last line matches what you wrote"), fg=GOOD)
                else:
                    self.sd_write_label.configure(text=f"read back: last line is '{lines[-1] if lines else ''}', "
                                                       f"expected '{expect}'", fg=BAD)
            if r["path"].upper().endswith(".CSV") and lines and lines[0].startswith("t_ms,"):
                self.sd_plot_csv(r["path"], lines)

    def sd_plot_csv(self, path: str, lines: list[str]):
        cols = lines[0].split(",")
        data = {c: [] for c in cols}
        for row in lines[1:]:
            vals = row.split(",")
            if len(vals) != len(cols):
                continue
            try:
                nums = [float(v) for v in vals]
            except ValueError:
                continue
            for c, v in zip(cols, nums):
                data[c].append(v)
        if len(data.get("t_ms", [])) < 2:
            return
        self.sd_file_data = {"path": path, "cols": data, "rows": len(data["t_ms"])}
        self.sd_graph_mode = "file"

    # ================================================================ drawing
    def draw(self, now: float):
        current = self.tabs.select()
        if current == str(self.radio_tab):
            self.draw_handset(now)
            self.draw_channels(now)
        if now >= self.next_dots:
            self.next_dots = now + 0.5
            self.draw_top(now)
        if now >= self.next_slow_draw:
            self.next_slow_draw = now + 0.2
            if now - self.rate_mark[0] >= 1.0:
                self.line_rate = (self.lines_seen - self.rate_mark[1]) / (now - self.rate_mark[0])
                self.rate_mark = (now, self.lines_seen)
            for name, fn in self.slow_draws(current):
                try:
                    fn(now)
                except Exception:
                    self.report_error(f"drawing {name}:\n" + traceback.format_exc())

    def slow_draws(self, current: str):
        if current == str(self.sensors_tab):
            return [("imu", self.draw_imu), ("baro", self.draw_baro), ("airspeed", self.draw_airspeed),
                    ("range", self.draw_range), ("gps", self.draw_gps), ("health", self.draw_health)]
        if current == str(self.radio_tab):
            return [("link", self.draw_link), ("controller", self.draw_controller)]
        if current == str(self.sd_tab):
            return [("sd card", self.draw_sd_card), ("sd graph", self.draw_sd_graph), ("sd rec", self.draw_rec_label)]
        return []

    # ---------------------------------------------------------------- top bar
    def health_of(self, stream: str, now: float) -> tuple[str, dict]:
        h = self.sensors.health.get(stream)
        if not self.link or not h or now - h[0] > STALE_S:
            return "no data", {}
        return str(h[1].get("state", "?")), h[1]

    def state_color(self, state: str) -> str:
        return GOOD if state == "ok" else WARN if state in ("starting", "partly") else GREY if state == "no data" \
            else BAD

    def radio_state(self, now: float) -> tuple[str, str]:
        if self.rust():
            return self.rust_radio_state(now)
        lk = self.state.link if self.link and now - self.state.link_at < 2 else {}
        if not lk:
            return "no data", "no link report"
        a_ok = 0 <= lk.get("tx_age_ms", -1) < 1500
        b_ok = 0 <= self.state.rx_age_ms < 300 and now - self.state.rx_at < 1
        if self.pocket():
            return ("ok", "XR1 B linked to the Pocket") if b_ok else \
                ("fault", "no RC at XR1 B: Pocket off, not bound, or out of range")
        if a_ok and b_ok:
            return "ok", "linked"
        if a_ok or b_ok:
            return "partly", "XR1 A linked, no RC at B" if a_ok else "RC at B, no telemetry at A"
        return "fault", "no link"

    def draw_top(self, now: float):
        for stream, title, _ in SENSORS:
            state, _ = self.health_of(stream, now)
            self.dots[stream].configure(fg=self.state_color(state))
        self.dots["radio"].configure(fg=self.state_color(self.radio_state(now)[0]))
        sd = {"ok": GOOD, "spi": WARN, "fail": BAD}.get(self.sd_status, GREY) if self.link else GREY
        if self.rust():
            d = self.latest("sd", now, 3.0)
            sd = GREY if not d else GOOD if d.get("ok") == 1 and not self.rust_sd_new_errors(now) else BAD
        self.dots["sd"].configure(fg=sd)
        st = self.state
        if self.uploading:
            pill = ("  uploading...  ", ACCENT)
        elif not self.link:
            pill = ("  not connected  ", BAD)
        elif self.rust():
            pill = (f"  {self.port_var.get()}: Rust flight firmware  ", GOOD)
        elif not self.ready():
            pill = (f"  {self.port_var.get()}: waiting for firmware  ", WARN)
        elif self.fw_outdated:
            pill = (f"  {self.port_var.get()}: old firmware, click Upload firmware  ", WARN)
        elif st.failsafe:
            pill = (f"  {self.port_var.get()}: connected, Teensy sending safe sticks  ", WARN)
        else:
            pill = (f"  {self.port_var.get()}: connected  ", GOOD)
        if pill[0] != self.status_text:
            self.status_text = pill[0]
            self.status.configure(text=pill[0], bg=pill[1])

    # ---------------------------------------------------------------- graph helper
    def series(self, stream: str, field: str, now: float, window: float, fn=None) -> list[tuple[float, float]]:
        out = []
        cutoff = now - window
        for t, d in reversed(self.sensors.history.get(stream, ())):
            if t < cutoff:
                break
            v = d.get(field)
            if isinstance(v, float):
                out.append((t, fn(v) if fn else v))
        out.reverse()
        return out

    def graph(self, c, x0, y0, x1, y1, series, now, window, min_span, unit="", fixed=None, time_label=True):
        """series: [(label, color, [(t, v), ...])]. Autoscaled with at least min_span."""
        c.create_rectangle(x0, y0, x1, y1, outline=GRID, fill=BG)
        vals = [v for _, _, pts in series for _, v in pts]
        if fixed:
            lo, hi = fixed
        elif vals:
            lo, hi = min(vals), max(vals)
            if hi - lo < min_span:
                mid = (hi + lo) / 2
                lo, hi = mid - min_span / 2, mid + min_span / 2
            pad = (hi - lo) * 0.08
            lo, hi = lo - pad, hi + pad
        else:
            c.create_text((x0 + x1) / 2, (y0 + y1) / 2, text="waiting for data", fill=DIM, font=(UI_FONT, 9))
            return
        span = hi - lo or 1.0
        for k in range(3):
            v = lo + span * (k + 0.5) / 3
            y = y1 - (v - lo) / span * (y1 - y0)
            c.create_line(x0, y, x1, y, fill=GRID, dash=(2, 4))
            c.create_text(x0 + 4, y - 1, anchor="sw", text=f"{fmt(v)}{unit}", fill=DIM, font=(UI_FONT, 8))
        if lo < 0 < hi:
            y = y1 - (0 - lo) / span * (y1 - y0)
            c.create_line(x0, y, x1, y, fill=GREY)
        if time_label:
            c.create_text(x0 + 4, y1 - 2, anchor="sw", text=f"-{window:.0f} s", fill=DIM, font=(UI_FONT, 8))
            c.create_text(x1 - 4, y1 - 2, anchor="se", text="now", fill=DIM, font=(UI_FONT, 8))
        for label, color, pts in series:
            if len(pts) < 2:
                continue
            step = max(1, len(pts) // 500)
            pts = pts[::step] + ([pts[-1]] if (len(pts) - 1) % step else [])
            coords = []
            for t, v in pts:
                x = x0 + (t - (now - window)) / window * (x1 - x0)
                y = y1 - (min(max(v, lo), hi) - lo) / span * (y1 - y0)
                coords += [max(x0, x), y]
            c.create_line(*coords, fill=color, width=2)
        lx, items = x1 - 6, []
        for label, color, pts in reversed(series):
            if label:
                item = c.create_text(lx, y0 + 4, anchor="ne", text=label, fill=color, font=(UI_FONT, 8, "bold"))
                items.append(item)
                box = c.bbox(item)
                lx = (box[0] if box else lx - 7 * len(label)) - 10
        if items:
            back = c.create_rectangle(lx + 4, y0 + 2, x1 - 2, y0 + 18, fill=BG, outline="")
            c.tag_lower(back, items[0])

    def panel_header(self, c, title: str, part: str, stream: str, now: float) -> tuple[str, dict]:
        w = c.winfo_width()
        c.create_text(12, 10, anchor="nw", text=title, fill=FG, font=(UI_FONT, 12, "bold"))
        item = c.create_text(12, 10, anchor="nw", text=title, font=(UI_FONT, 12, "bold"))
        box = c.bbox(item)
        x = (box[2] if box else 12 + 11 * len(title)) + 8
        c.delete(item)
        c.create_text(x, 13, anchor="nw", text=part, fill=DIM, font=(UI_FONT, 9))
        state, h = self.health_of(stream, now)
        color = self.state_color(state)
        rate = f"   {h.get('rate_hz', 0):g} Hz" if h else ""
        c.create_text(w - 12, 12, anchor="ne", text=f"● {state}{rate}", fill=color, font=(UI_FONT, 10, "bold"))
        return state, h

    def latest(self, stream: str, now: float, max_age: float = 2.0) -> dict | None:
        item = self.sensors.latest.get(stream)
        return item[1] if item and self.link and now - item[0] <= max_age else None

    @staticmethod
    def big(c, x, y, text, color=FG, size=20, anchor="nw"):
        return c.create_text(x, y, anchor=anchor, text=text, fill=color, font=(UI_FONT, size, "bold"))

    @staticmethod
    def small(c, x, y, text, color=DIM, anchor="nw", size=9):
        return c.create_text(x, y, anchor=anchor, text=text, fill=color, font=(UI_FONT, size))

    # ---------------------------------------------------------------- sensor panels
    def attitude(self, c, cx, cy, r, roll_deg, pitch_deg, ok):
        n = 72
        circle = [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)]
        c.create_oval(cx - r, cy - r, cx + r, cy + r, fill=SKY if ok else BG, outline="")
        if ok:
            phi = math.radians(roll_deg)
            d = max(-r * 0.95, min(r * 0.95, pitch_deg * r / 40))
            nx, ny = math.sin(phi), math.cos(phi)          # points to the ground
            hx, hy = cx + d * nx, cy + d * ny               # horizon centre
            ground = []
            for i in range(n):
                a, b = circle[i], circle[(i + 1) % n]
                da = (a[0] - hx) * nx + (a[1] - hy) * ny
                db = (b[0] - hx) * nx + (b[1] - hy) * ny
                if da >= 0:
                    ground.append(a)
                if (da >= 0) != (db >= 0):
                    f = da / (da - db)
                    ground.append((a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])))
            if len(ground) >= 3:
                c.create_polygon(*[v for pt in ground for v in pt], fill=GROUND, outline="")
            ex, ey = math.cos(phi), -math.sin(phi)          # along the horizon
            for deg in (-20, -10, 10, 20):                 # pitch ladder
                dd = d - deg * r / 40
                if abs(dd) < r * 0.75:
                    px, py = cx + dd * nx, cy + dd * ny
                    half = r * (0.22 if deg % 20 else 0.34)
                    c.create_line(px - ex * half, py - ey * half, px + ex * half, py + ey * half, fill="#c9d3dd")
            half = math.sqrt(max(r * r - d * d, 0))
            c.create_line(hx - ex * half, hy - ey * half, hx + ex * half, hy + ey * half, fill=RXC, width=3)
            # roll pointer on the top arc
            px, py = cx + (r - 9) * math.sin(-phi), cy - (r - 9) * math.cos(-phi)
            c.create_oval(px - 4, py - 4, px + 4, py + 4, fill=RXC, outline="")
        for deg in (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60):
            a = math.radians(deg)
            x0, y0 = cx + r * math.sin(a), cy - r * math.cos(a)
            k = 0.88 if deg % 30 == 0 else 0.93
            c.create_line(x0, y0, cx + k * r * math.sin(a), cy - k * r * math.cos(a), fill=FG, width=2)
        c.create_oval(cx - r, cy - r, cx + r, cy + r, outline=DIM, width=2)
        c.create_line(cx - r * 0.5, cy, cx - r * 0.15, cy, cx, cy + r * 0.12, cx + r * 0.15, cy, cx + r * 0.5, cy,
                      fill=WARN, width=3)
        if not ok:
            c.create_text(cx, cy + r * 0.45, text="no IMU data", fill=DIM, font=(UI_FONT, 9))

    def draw_imu(self, now: float):
        c = self.panels["imu"]
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        self.panel_header(c, "IMU", "BNO085 attitude", "imu", now)
        d = self.latest("imu", now)
        ok = bool(d and isinstance(d.get("roll_deg"), float))
        roll, pitch, yaw = (d["roll_deg"], d["pitch_deg"], d["yaw_deg"]) if ok else (0.0, 0.0, 0.0)
        r = max(30, min((h - 40) * 0.30, w * 0.20))
        cx, cy = 18 + r, 40 + r
        self.attitude(c, cx, cy, r, roll, pitch, ok)
        x = cx + r + 24
        for i, (name, val, color) in enumerate((("roll", roll, ACCENT), ("pitch", pitch, GOOD), ("yaw", yaw, PURPLE))):
            y = 42 + i * (r * 2 / 3)
            self.small(c, x, y, name, color, size=10)
            self.big(c, x + 52, y - 6, f"{val:+6.1f}°" if ok else "--", size=17)
        if ok:
            acc = d.get("accuracy")
            self.small(c, x, cy + r - 12, f"calibration {acc:.0f}/3" if isinstance(acc, float) else "")
        gy0 = cy + r + 14
        self.graph(c, 10, gy0, w - 10, h - 24, [
            ("roll", ACCENT, self.series("imu", "roll_deg", now, 20)),
            ("pitch", GOOD, self.series("imu", "pitch_deg", now, 20))], now, 20, 10, "°")
        self.small(c, 12, h - 6, "Tilt the board: the horizon and the graph follow.", anchor="sw", size=8)

    def draw_baro(self, now: float):
        c = self.panels["baro"]
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        self.panel_header(c, "Barometer", "MS5611", "baro", now)
        d = self.latest("baro", now)
        p = d.get("pressure_pa") if d else None
        if isinstance(p, float) and self.baro_ref <= 0:
            self.baro_ref = p
        if isinstance(p, float):
            avg = self.mean_recent("baro", "pressure_pa", now, 0.5) or p  # one sample is ~±0.15 m of noise
            alt = baro_alt(avg, self.baro_ref)
            self.big(c, 12, 38, f"{alt:+.2f} m", size=22)
            self.small(c, 12, 74, "height change since zero", size=9)
            self.big(c, w * 0.55, 42, f"{p:,.0f} Pa", size=14)
            temp = d.get("temp_c")
            self.small(c, w * 0.55, 70, f"{temp:.1f} °C" if isinstance(temp, float) else "", size=10)
        else:
            self.big(c, 12, 38, "--", size=22)
        c.create_text(w - 12, 74, anchor="ne", text="[ zero height ]", fill=ACCENT, font=(UI_FONT, 10, "underline"),
                      tags=("zero_alt",))
        ref = self.baro_ref
        self.graph(c, 10, 96, w - 10, h - 24, [
            ("height (m)", ACCENT, self.series("baro", "pressure_pa", now, 30, lambda v: baro_alt(v, ref)))],
            now, 30, 0.5, " m")
        self.small(c, 12, h - 6, "Lift the board 1 m: height goes up ~1 m (about -12 Pa).", anchor="sw", size=8)

    def draw_airspeed(self, now: float):
        c = self.panels["airspeed"]
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        self.panel_header(c, "Airspeed", "MS4525DO pitot", "airspeed", now)
        d = self.latest("airspeed", now)
        if d and isinstance(d.get("diff_pa"), float):
            self.big(c, 12, 38, f"{d['diff_pa']:+.1f} Pa", size=22)
            self.small(c, 12, 74, "pressure difference (pitot - static)", size=9)
            v = d.get("airspeed_mps")
            self.big(c, w * 0.62, 42, f"{v:.1f} m/s" if isinstance(v, float) else "--", size=14)
            temp = d.get("temp_c")
            self.small(c, w * 0.62, 70, f"{temp:.1f} °C" if isinstance(temp, float) else "", size=10)
        else:
            self.big(c, 12, 38, "--", size=22)
        self.graph(c, 10, 96, w - 10, h - 24, [
            ("diff pressure (Pa)", ACCENT, self.series("airspeed", "diff_pa", now, 30)),
            ("airspeed (m/s)", GOOD, self.series("airspeed", "airspeed_mps", now, 30))], now, 30, 6)
        self.small(c, 12, h - 6, "Blow gently into the pitot tube: the pressure jumps up.", anchor="sw", size=8)

    def draw_range(self, now: float):
        c = self.panels["range"]
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        self.panel_header(c, "Lidar", "VL53L1X distance", "range", now)
        d = self.latest("range", now)
        if d and isinstance(d.get("distance_mm"), float):
            status = d.get("status")
            valid = status == 0.0
            self.big(c, 12, 38, f"{d['distance_mm']:.0f} mm", size=22, color=FG if valid else WARN)
            self.small(c, 12, 74, "valid reading" if valid else f"range status {status:.0f} (no target / too far?)",
                       GOOD if valid else WARN, size=9)
            # bar 0..1.5 m
            x0, x1 = w * 0.55, w - 14
            frac = max(0.0, min(1.0, d["distance_mm"] / 1500))
            c.create_rectangle(x0, 48, x1, 64, outline=GRID)
            c.create_rectangle(x0, 48, x0 + frac * (x1 - x0), 64, fill=ACCENT, outline="")
            self.small(c, x0, 68, "0", size=8)
            self.small(c, x1, 68, "1.5 m", anchor="ne", size=8)
        else:
            self.big(c, 12, 38, "--", size=22)
        self.graph(c, 10, 96, w - 10, h - 24, [("distance (mm)", ACCENT, self.series("range", "distance_mm", now, 30))],
                   now, 30, 100, " mm")
        self.small(c, 12, h - 6, "Hold a hand 30 cm in front of it: about 300 mm.", anchor="sw", size=8)

    def draw_gps(self, now: float):
        c = self.panels["gps"]
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        self.panel_header(c, "GPS", "PA1010D", "gps", now)
        d = self.latest("gps", now, 3.0)
        if d and isinstance(d.get("sats"), float):
            fix = int(d.get("fix", 0.0)) if isinstance(d.get("fix"), float) else 0
            fix_text, color = {0: ("no fix", WARN), 1: ("GPS fix", GOOD), 2: ("DGPS fix", GOOD)}.get(fix, ("fix", GOOD))
            self.big(c, 12, 38, f"{d['sats']:.0f} sats", size=22)
            self.small(c, 12, 74, fix_text, color, size=10)
            hd = d.get("hdop")
            lines = [f"HDOP {hd:.1f}" if isinstance(hd, float) and hd < 50 else "HDOP --"]
            if fix:
                lines.append(f"{d.get('lat_deg', 0):.6f}, {d.get('lon_deg', 0):.6f}")
                lines.append(f"alt {d.get('alt_m', 0):.1f} m   {d.get('speed_mps', 0):.1f} m/s")
            c.create_text(w * 0.5, 42, anchor="nw", text="\n".join(lines), fill=FG, font=(MONO, 10))
        else:
            self.big(c, 12, 38, "--", size=22)
        self.graph(c, 10, 96, w - 10, h - 24, [("satellites", ACCENT, self.series("gps", "sats", now, 60))],
                   now, 60, 4)
        self.small(c, 12, h - 6, "Needs a view of the sky; indoors 0 satellites is normal.", anchor="sw", size=8)

    def draw_health(self, now: float):
        c = self.panels["health"]
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        c.create_text(12, 10, anchor="nw", text="Update rates", fill=FG, font=(UI_FONT, 12, "bold"))
        self.small(c, w - 12, 13, f"{self.line_rate:.0f} lines/s from the board" if self.link else "not connected",
                   anchor="ne")
        row_h = min(44, (h - 90) / len(SENSORS))
        bx0, bx1 = 110, w - 150
        for i, (stream, title, part) in enumerate(SENSORS):
            y = 44 + i * row_h
            state, hd = self.health_of(stream, now)
            color = self.state_color(state)
            c.create_text(12, y, anchor="nw", text=f"● {title}", fill=color, font=(UI_FONT, 10, "bold"))
            self.small(c, 26, y + 17, part, size=8)
            rate = float(hd.get("rate_hz", 0)) if hd else 0.0
            exp = EXPECTED_HZ[stream]
            frac = max(0.0, min(1.0, rate / (exp * 1.2)))
            c.create_rectangle(bx0, y + 2, bx1, y + 18, outline=GRID)
            c.create_rectangle(bx0, y + 2, bx0 + frac * (bx1 - bx0), y + 18, fill=color, outline="")
            ex = bx0 + (bx1 - bx0) / 1.2
            c.create_line(ex, y, ex, y + 20, fill=FG, dash=(2, 2))
            errs = hd.get("errors") if hd else None
            r = self.restarts.get(stream)
            if r and isinstance(errs, float):
                errs = max(0.0, errs - r["errors0"])  # count again from the restart
            text = f"{rate:g} Hz" + (f"  {errs:.0f} err" if isinstance(errs, float) and errs else "")
            text_color = FG
            if r and not r["done"]:
                text, text_color = "restarting...", WARN
            c.create_text(bx1 + 8, y + 2, anchor="nw", text=text, fill=text_color, font=(UI_FONT, 9))
            c.create_text(w - 12, y + 2, anchor="ne", text="restart", fill=ACCENT, font=(UI_FONT, 9, "underline"),
                          tags=(f"restart_{stream}",))
        self.small(c, 12, h - 6, "Dashed line = expected rate. 'restart' re-initialises one sensor.\n"
                                 f"Board: {self.state.hello or 'no firmware answer yet'}", anchor="sw", size=8)

    # ---------------------------------------------------------------- radio tab
    @staticmethod
    def switch_word(positions: int, us: int) -> str:
        """Where a received switch channel sits (Pocket mode)."""
        if positions == 3:
            return "up" if us < 1250 else "mid" if us < 1750 else "down"
        if positions == 0:
            return "HELD" if us > 1500 else "off"
        return "ON" if us > 1500 else "off"

    def draw_handset_pocket(self, now: float):
        c, hs, st = self.hc, self.hs, self.state
        fresh = st.rx_at and now - st.rx_at < 1.0 and 0 <= st.rx_age_ms < 500
        rx = st.rx_us
        for name, (r, t) in self.switch_boxes.items():
            sw = hs.switches[name]
            got = rx[sw.channel - 1]
            seen = fresh and not (self.rust() and sw.channel > 8)  # Rust logs ch1-8 only
            word = self.switch_word(sw.positions, got) if seen else "--"
            on = seen and word not in ("off", "up")
            c.itemconfigure(r, fill=RXC if on else BG, outline=RXC if on else DIM)
            c.itemconfigure(t, text=f"{word}  {got}" if seen else "not logged" if fresh else "no signal")
        recv = {"left": (us_to_stick(rx[3]), us_to_throttle(rx[2]) * 2 - 1),
                "right": (us_to_stick(rx[0]), us_to_stick(rx[1]))}
        for side, (x0, ring, dot) in self.gimbals.items():
            if fresh:
                rx_, ry_ = recv[side]
                gx, gy = x0 + 100 + rx_ * 92, 196 - ry_ * 92
                c.coords(ring, gx - 13, gy - 13, gx + 13, gy + 13)
                c.coords(dot, gx - 8, gy - 8, gx + 8, gy + 8)
                c.itemconfigure(dot, fill=RXC)
            else:
                c.coords(ring, 0, 0, 0, 0)
                c.coords(dot, 0, 0, 0, 0)
        pot = max(0.0, min(1.0, (rx[9] - US_MIN) / (US_MAX - US_MIN))) if fresh else 0.0
        c.coords(self.pot_bar, 110, 352, 110 + 380 * pot, 364)
        c.itemconfigure(self.pot_bar, fill=RXC)
        for rect in self.key_caps.values():
            c.itemconfigure(rect, fill=BG)
        c.coords(self.pause_box, 24, 378, 496, 426)
        c.itemconfigure(self.pause_text, text="POCKET MODE: sticks and switches above are what the\n"
                                              "RadioMaster Pocket sends (received by XR1 B)", font=(UI_FONT, 10, "bold"))
        c.coords(self.pause_text, 260, 402)
        c.tag_raise(self.pause_box)
        c.tag_raise(self.pause_text)
        if self.rust():
            text = ("RUST FIRMWARE: MAVLink RC from the Pocket (ch1-8)" if fresh else
                    "RUST FIRMWARE: no MAVLink RC (Pocket link mode must be MAVLink)")
        else:
            text = ("POCKET MODE: move the Pocket's sticks and switches" if fresh else
                    "POCKET MODE: no RC at XR1 B (Pocket off, not bound or out of range?)")
        color = GOOD if fresh else WARN
        if self.key_label.cget("text") != text:
            self.key_label.configure(text=text, fg=color)
        if self.latency_label.cget("text"):
            self.latency_label.configure(text="")

    def draw_handset(self, now: float):
        c, hs, st = self.hc, self.hs, self.state
        if self.pocket():
            self.draw_handset_pocket(now)
            return
        for _, _, dot in self.gimbals.values():
            c.itemconfigure(dot, fill=ACCENT)
        c.itemconfigure(self.pot_bar, fill=ACCENT)
        c.itemconfigure(self.pause_text, font=(UI_FONT, 12, "bold"))
        c.coords(self.pause_text, 260, 200)
        fresh = st.rx_at and now - st.rx_at < 1.0 and 0 <= st.rx_age_ms < 500
        rx = st.rx_us
        for name, (r, t) in self.switch_boxes.items():
            sw = hs.switches[name]
            on = sw.pos > 0
            c.itemconfigure(r, fill=ACCENT if on else BG, outline=ACCENT if on else DIM)
            got = rx[sw.channel - 1] if fresh else 0
            c.itemconfigure(t, text=f"{sw.label()}  {sw.us()}" + (f"\nrx {got}" if fresh else ""))
        sent = {"left": (hs.yaw, hs.throttle * 2 - 1), "right": (hs.roll, hs.pitch)}
        recv = {"left": (us_to_stick(rx[3]), us_to_throttle(rx[2]) * 2 - 1),
                "right": (us_to_stick(rx[0]), us_to_stick(rx[1]))}
        for side, (x0, ring, dot) in self.gimbals.items():
            sx, sy = sent[side]
            cx, cy = x0 + 100 + sx * 92, 196 - sy * 92
            c.coords(dot, cx - 8, cy - 8, cx + 8, cy + 8)
            if fresh:
                rx_, ry_ = recv[side]
                gx, gy = x0 + 100 + rx_ * 92, 196 - ry_ * 92
                c.coords(ring, gx - 13, gy - 13, gx + 13, gy + 13)
            else:
                c.coords(ring, 0, 0, 0, 0)
        c.coords(self.pot_bar, 110, 352, 110 + 380 * hs.pot, 364)
        held = set(hs.held)
        if hs.precision:
            held.add("shift")
        for key, rect in self.key_caps.items():
            c.itemconfigure(rect, fill=GOOD if key in held else BG)
        if self.typing():
            c.coords(self.pause_box, 40, 150, 480, 250)
            c.itemconfigure(self.pause_text, text="KEYS PAUSED\nyou're typing in a text box\n"
                                                  "press Esc or click here to fly again")
            c.tag_raise(self.pause_box)
            c.tag_raise(self.pause_text)
            text, color = "KEYS PAUSED: typing in a text box (Esc or click the handset)", WARN
        else:
            c.coords(self.pause_box, 0, 0, 0, 0)
            c.itemconfigure(self.pause_text, text="")
            text, color = "KEYS ACTIVE: W/S throttle, A/D yaw, arrows pitch/roll, 1-4 switches", GOOD
        if self.key_label.cget("text") != text:
            self.key_label.configure(text=text, fg=color)
        if self.latency_label.cget("text") != self.switch_latency:
            self.latency_label.configure(text=self.switch_latency)

    def draw_channels(self, now: float):
        st, hs = self.state, self.hs
        fresh = st.rx_at and now - st.rx_at < 1.0 and 0 <= st.rx_age_ms < 500
        rx = st.rx_us
        sent_ch = hs.channels()
        pocket = self.pocket()
        mid, width = 193, 194
        for i, (s_item, g_item, txt) in enumerate(self.ch_items):
            y = 24 + i * 22
            if pocket:  # only what arrived, full bar height
                self.cc.coords(s_item, 0, 0, 0, 0)
                if fresh and not (self.rust() and i >= 8):  # Rust logs ch1-8 only
                    gx = 96 + width * (max(US_MIN, min(US_MAX, rx[i])) - US_MIN) / (US_MAX - US_MIN)
                    self.cc.coords(g_item, min(mid, gx), y + 2, max(mid, gx), y + 14)
                    self.cc.itemconfigure(txt, text=f"     {rx[i]:5d}", fill=FG)
                else:
                    self.cc.coords(g_item, 0, 0, 0, 0)
                    self.cc.itemconfigure(txt, text="        --", fill=DIM)
                continue
            sx = 96 + width * (sent_ch[i] - US_MIN) / (US_MAX - US_MIN)
            self.cc.coords(s_item, min(mid, sx), y + 2, max(mid, sx), y + 8)
            if fresh:
                gx = 96 + width * (max(US_MIN, min(US_MAX, rx[i])) - US_MIN) / (US_MAX - US_MIN)
                self.cc.coords(g_item, min(mid, gx), y + 9, max(mid, gx), y + 14)
                diff = rx[i] - sent_ch[i]
                self.cc.itemconfigure(txt, text=f"{sent_ch[i]:4d} {rx[i]:5d} {diff:+4d}",
                                      fill=FG if abs(diff) <= 20 else WARN)
            else:
                self.cc.coords(g_item, 0, 0, 0, 0)
                self.cc.itemconfigure(txt, text=f"{sent_ch[i]:4d}    --", fill=FG)

    def draw_link(self, now: float):
        if self.rust():
            return self.draw_link_rust(now)
        c = self.lc
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        state, text = self.radio_state(now)
        lk = self.state.link if state != "no data" else {}
        c.create_text(10, 8, anchor="nw", text=f"● {text}", fill=self.state_color(state),
                      font=(UI_FONT, 11, "bold"))
        if lk:
            up, down = lk.get("up_lq", 0), lk.get("down_lq", 0)
            col = (lambda v: GOOD if v >= 90 else WARN if v >= 50 else BAD)
            self.small(c, 10, 34, "uplink LQ", size=9)
            self.big(c, 10, 48, f"{up}%", col(up), size=18)
            if self.pocket():
                self.small(c, w * 0.40, 34, "signal (RSSI)", size=9)
                self.big(c, w * 0.40, 48, f"{lk.get('up_rssi1')} dBm", size=18)
            else:
                self.small(c, w * 0.34, 34, "telemetry LQ", size=9)
                self.big(c, w * 0.34, 48, f"{down}%", col(down), size=18)
                ping = self.state.last_ping
                self.small(c, w * 0.68, 34, "last ping", size=9)
                self.big(c, w * 0.68, 48, f"{ping[2]} ms" if ping else "--", size=18)
            info = (f"RSSI {lk.get('up_rssi1')}/{lk.get('up_rssi2')} dBm  SNR {lk.get('up_snr')} dB  "
                    f"mode {lk.get('rf_mode')}  power {lk.get('tx_power')}\n"
                    + (f"RC frames received {lk.get('rc_received')}  bad CRC {lk.get('bad_crc_b')}" if self.pocket()
                       else f"RC frames sent {lk.get('rc_sent')}  received {lk.get('rc_received')}  "
                            f"bad CRC {lk.get('bad_crc_a')}/{lk.get('bad_crc_b')}"))
            c.create_text(10, 82, anchor="nw", text=info, fill=DIM, font=(UI_FONT, 8))
        else:
            self.small(c, 10, 40, "no link report from the board yet", size=10)
        hist = [x for x in self.link_hist if x[0] >= now - 120]
        gy = 118
        mid = gy + (h - 8 - gy) * 0.55
        lq = [("uplink LQ %", ACCENT, [(x[0], float(x[1])) for x in hist])]
        if not self.pocket():
            lq.append(("telemetry LQ %", RXC, [(x[0], float(x[2])) for x in hist]))
        self.graph(c, 8, gy, w - 8, mid, lq,
                   now, 120, 10, fixed=(0, 118), time_label=False)
        self.graph(c, 8, mid + 6, w - 8, h - 8, [("uplink RSSI dBm", PURPLE, [(x[0], float(x[3])) for x in hist])],
                   now, 120, 20)

    def draw_link_rust(self, now: float):
        c = self.lc
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        state, text = self.radio_state(now)
        c.create_text(10, 8, anchor="nw", text=f"● {text}", fill=self.state_color(state), font=(UI_FONT, 11, "bold"))
        r = self.latest("radio", now, 3.0)
        hist = list(self.sensors.history.get("radio", ()))
        rate = 0.0
        recent = [x for x in hist if x[0] >= now - 3]
        if len(recent) >= 2 and isinstance(recent[-1][1].get("rx_msgs"), float):
            dt = recent[-1][0] - recent[0][0]
            rate = (recent[-1][1]["rx_msgs"] - recent[0][1].get("rx_msgs", 0)) / dt if dt > 0 else 0.0
        self.small(c, 10, 34, "msgs/s in", size=9)
        self.big(c, 10, 48, f"{rate:.0f}" if r else "--", size=18)
        self.small(c, w * 0.34, 34, "RSSI (raw)", size=9)
        self.big(c, w * 0.34, 48, f"{r.get('rssi', 0):.0f}" if r else "--", size=18)
        self.small(c, w * 0.64, 34, "ground station", size=9)
        self.big(c, w * 0.64, 48, ("seen" if r.get("gcs_seen") else "none") if r else "--", size=18)
        info = (f"in {r.get('rx_msgs', 0):.0f} (dropped {r.get('rx_drops', 0):.0f})   out {r.get('tx_msgs', 0):.0f} "
                f"(dropped {r.get('tx_drops', 0):.0f})   remote RSSI {r.get('remrssi', 0):.0f}" if r else
                "no 'radio' stream yet")
        c.create_text(10, 82, anchor="nw", text=info, fill=DIM, font=(UI_FONT, 8))
        if state != "ok":
            c.create_text(10, 100, anchor="nw", width=w - 20, fill=WARN, font=(UI_FONT, 9), text=(
                "The Rust radio driver reads MAVLink at 460800 baud. With the Pocket's ExpressLRS link in Normal "
                "mode XR1 B sends CRSF, so nothing arrives here. Pocket: ExpressLRS Lua > Other Devices > XR1 B > "
                "serial protocol MAVLink, then (XR1 B unplugged) Link Mode > MAVLink. 'Upload firmware' (C++) "
                "reads CRSF again after you switch back."))
            return
        gy = 118
        self.graph(c, 8, gy, w - 8, h - 8, [("RSSI (raw)", PURPLE, self.series("radio", "rssi", now, 120))],
                   now, 120, 20)

    def draw_controller(self, now: float):
        c = self.fc
        c.delete("all")
        w = c.winfo_width()
        if self.rust():
            return self.draw_controller_rust(now, c, w)
        d = self.latest("ctrl", now)
        mode = str(d.get("mode")) if d else ""
        color = {"MANUAL": ACCENT, "STABILIZE": GOOD, "FAILSAFE": BAD}.get(mode, GREY)
        c.create_rectangle(4, 4, 134, 42, fill=color if d else BG, outline=color)
        c.create_text(69, 17, text=mode or "no data", fill="#111" if d else DIM, font=(UI_FONT, 11, "bold"))
        c.create_text(69, 33, text="SB picks it" if d else "upload firmware", fill="#111" if d else DIM,
                      font=(UI_FONT, 8))
        axes = [("roll", "pilot_roll", "cmd_roll", True), ("pitch", "pilot_pitch", "cmd_pitch", True),
                ("yaw", "pilot_yaw", "cmd_yaw", True), ("throttle", "pilot_thr", "cmd_thr", False)]
        x = 152
        cell = (w - x - 8) / 4
        for name, pk, ck, signed in axes:
            c.create_text(x, 2, anchor="nw", text=name, fill=FG, font=(UI_FONT, 9, "bold"))
            for j, (key, col) in enumerate(((pk, ACCENT), (ck, GOOD))):
                y = 20 + j * 13
                x0, x1 = x, x + cell - 14
                c.create_rectangle(x0, y, x1, y + 10, outline=GRID)
                v = d.get(key) if d else None
                if isinstance(v, float):
                    if signed:
                        m = (x0 + x1) / 2
                        e = m + max(-1, min(1, v)) * (x1 - x0) / 2
                        c.create_rectangle(min(m, e), y, max(m, e), y + 10, fill=col, outline="")
                    else:
                        c.create_rectangle(x0, y, x0 + max(0, min(1, v)) * (x1 - x0), y + 10, fill=col, outline="")
            x += cell

    def draw_controller_rust(self, now: float, c, w: int):
        d = self.latest("ctrl", now)
        state = str(d.get("state")) if d else ""
        armed = bool(d and d.get("armed"))
        color = BAD if armed else {"manual": ACCENT, "stabilize": GOOD, "failsafe": BAD}.get(state, GREY)
        c.create_rectangle(4, 4, 134, 42, fill=color if d else BG, outline=color)
        c.create_text(69, 17, text=state.upper() or "no data", fill="#111" if d else DIM, font=(UI_FONT, 11, "bold"))
        c.create_text(69, 33, text=("ARMED" if armed else "not armed") if d else "Rust flight",
                      fill="#111" if d else DIM, font=(UI_FONT, 8))
        axes = [("roll", "roll_cmd", True), ("pitch", "pitch_cmd", True), ("yaw", "yaw_cmd", True),
                ("throttle", "thr_cmd", False)]
        x = 152
        cell = (w - x - 8) / 4
        for name, key, signed in axes:
            c.create_text(x, 2, anchor="nw", text=name + " cmd", fill=FG, font=(UI_FONT, 9, "bold"))
            x0, x1, y = x, x + cell - 14, 22
            c.create_rectangle(x0, y, x1, y + 14, outline=GRID)
            v = d.get(key) if d else None
            if isinstance(v, float):
                if signed:
                    m = (x0 + x1) / 2
                    e = m + max(-1, min(1, v)) * (x1 - x0) / 2
                    c.create_rectangle(min(m, e), y, max(m, e), y + 14, fill=GOOD, outline="")
                else:
                    c.create_rectangle(x0, y, x0 + max(0, min(1, v)) * (x1 - x0), y + 14, fill=GOOD, outline="")
            x += cell

    def draw_sd_card_rust(self, now: float, c, w: int):
        d = self.latest("sd", now, 3.0)
        diag = self.rust_sd_diag
        bus = next((t[4:] for t in diag.split() if t.startswith("bus=")), "")
        new_errors = self.rust_sd_new_errors(now)
        if d and d.get("ok") == 1:
            c.create_text(10, 8, anchor="nw", text="● Rust logger writing" + (f" ({bus})" if bus else ""),
                          fill=GOOD if not new_errors else WARN, font=(UI_FONT, 11, "bold"))
        elif d:
            logging_off = not self.rust_logging
            c.create_text(10, 8, anchor="nw", text="● logging stopped" if logging_off else "● card problem",
                          fill=GREY if logging_off else BAD, font=(UI_FONT, 11, "bold"))
        else:
            c.create_text(10, 8, anchor="nw", text="● no 'sd' report yet", fill=GREY, font=(UI_FONT, 11, "bold"))
        file = self.rust_sd_file or "?"
        c.create_text(10, 30, anchor="nw", fill=FG, font=(UI_FONT, 10), text=f"file {file}")
        c.create_text(10, 48, anchor="nw", width=w - 20, fill=DIM, font=(UI_FONT, 8),
                      text=diag or "card details: click 'Check card'")
        if d:
            c.create_text(10, 80, anchor="nw", fill=FG, font=(UI_FONT, 9), text=(
                f"{d.get('bytes', 0) / 1024:.1f} KB written   {d.get('kbps', 0):.1f} kB/s   "
                f"slowest write {d.get('max_write_us', 0) / 1000:.1f} ms"))
            bad = new_errors or d.get("dropped", 0)
            old = "" if new_errors or not d.get("errors") else " (all before the card started; none since)"
            c.create_text(10, 98, anchor="nw", fill=BAD if bad else DIM, font=(UI_FONT, 9),
                          text=f"errors {d.get('errors', 0):.0f}{old}   lines dropped {d.get('dropped', 0):.0f}")
        v = self.rust_sd
        if v.get("action") == "verify":
            c.create_text(10, 118, anchor="nw", fill=GOOD if v.get("ok") else BAD, font=(UI_FONT, 9, "bold"),
                          text=f"read back {v.get('file', '')}: " +
                               (f"OK, {v.get('bytes', 0)} bytes match" if v.get("ok") else "FAILED"))

    # ---------------------------------------------------------------- SD tab
    def draw_sd_card(self, now: float):
        c = self.sd_card_canvas
        c.delete("all")
        w = c.winfo_width()
        if self.rust():
            return self.draw_sd_card_rust(now, c, w)
        info = self.sd_info
        if self.fw_outdated:
            c.create_text(10, 8, anchor="nw", text="\u25cf old firmware on the board", fill=WARN,
                          font=(UI_FONT, 11, "bold"))
            c.create_text(10, 32, anchor="nw", width=w - 20, fill=FG, font=(UI_FONT, 9),
                          text=f"The board runs the test bench firmware {self.fw_built()}, which has no SD card "
                               "commands yet. Click 'Upload firmware' (top left, yellow); it takes about 40 s "
                               "and reconnects by itself.")
            return
        if self.sd_status == "ok" and info:
            c.create_text(10, 8, anchor="nw", text=f"● card OK   {info.get('type', '')}", fill=GOOD,
                          font=(UI_FONT, 11, "bold"))
            size, free = float(info.get("volume_mb", 0) or 0), float(info.get("free_mb", 0) or 0)
            c.create_text(10, 32, anchor="nw", fill=FG, font=(UI_FONT, 10),
                          text=f"{info.get('fs', '?')}   {info.get('size_mb', '?')} MB card   "
                               f"{free:.0f} MB free")
            x0, x1 = 10, w - 10
            used = 1 - free / size if size else 0
            c.create_rectangle(x0, 56, x1, 72, outline=GRID)
            c.create_rectangle(x0, 56, x0 + used * (x1 - x0), 72, fill=ACCENT, outline="")
            self.small(c, x0, 74, f"{used * 100:.0f}% used", size=8)
        elif self.sd_status in ("spi", "fail"):
            c.create_text(10, 8, anchor="nw", text="● card problem", fill=WARN if self.sd_status == "spi" else BAD,
                          font=(UI_FONT, 11, "bold"))
            c.create_text(10, 32, anchor="nw", width=w - 20, fill=FG, font=(UI_FONT, 9),
                          text=self.sd_error or "see the speed test output")
        else:
            c.create_text(10, 8, anchor="nw", text="● not checked yet", fill=GREY, font=(UI_FONT, 11, "bold"))
            self.small(c, 10, 32, "Click 'Check card' (connected to the test bench firmware).", size=9)
        sp = self.sd_speed
        y = 96
        if sp.get("running"):
            self.small(c, 10, y, "speed test running...", ACCENT, size=9)
        elif "write" in sp:
            top = max(sp["write"], sp["read"], 1)
            for j, (name, val, col) in enumerate((("write", sp["write"], ACCENT), ("read", sp["read"], GOOD))):
                yy = y + j * 22
                c.create_text(10, yy, anchor="nw", text=name, fill=FG, font=(UI_FONT, 9))
                c.create_rectangle(60, yy + 2, w - 110, yy + 16, outline=GRID)
                c.create_rectangle(60, yy + 2, 60 + val / top * (w - 170), yy + 16, fill=col, outline="")
                c.create_text(w - 104, yy, anchor="nw", text=f"{val:.0f} KB/s", fill=FG, font=(UI_FONT, 9))
        elif sp.get("result"):
            self.small(c, 10, y, f"speed test: {sp['result']}", WARN, size=9)

    def draw_rec_label(self, now: float):
        if self.rust():
            logging = self.rust_logging
            text = "Stop logging" if logging else "Start new log"
            if self.rec_btn.cget("text") != text:
                self.rec_btn.configure(text=text)
            d = self.latest("sd", now, 3.0)
            label = (f"Rust logger: {self.rust_sd_file or '?'}, {d.get('bytes', 0) / 1024:.1f} KB so far"
                     if d and logging else "Rust logger stopped (file closed)" if not logging else "Rust logger: no report")
            if self.rec_label.cget("text") != label:
                self.rec_label.configure(text=label, fg=RXC if logging else DIM)
            return
        if self.rec_btn.cget("text") in ("Stop logging", "Start new log"):
            self.rec_btn.configure(text="Stop recording" if self.sd_recording else "Start recording")
        if not self.sd_recording:
            return
        d = self.latest("sdrec", now, 3.0)
        if d:
            mx = d.get("max_write_us", 0.0) / 1000
            self.rec_label.configure(
                text=f"recording {self.sd_recording}: {d.get('lines', 0):.0f} lines, "
                     f"{d.get('bytes', 0) / 1024:.1f} KB on the card, slowest write {mx:.1f} ms, "
                     f"errors {d.get('errors', 0):.0f}", fg=RXC)
        else:
            self.rec_label.configure(text=f"recording {self.sd_recording}...", fg=RXC)

    def draw_sd_graph(self, now: float):
        c = self.sd_graph
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if self.rust():
            c.create_text(10, 6, anchor="nw", fill=FG, font=(UI_FONT, 10, "bold"),
                          text="Rust logger: what goes onto the card (every stream the firmware prints)")
            midy = 26 + (h - 34) / 2
            self.graph(c, 8, 26, w - 8, midy - 3, [("KB written", RXC, self.series("sd", "bytes", now, 120,
                                                                                  lambda v: v / 1024))],
                       now, 120, 1, " KB", time_label=False)
            self.graph(c, 8, midy + 3, w - 8, h - 8, [("kB/s", ACCENT, self.series("sd", "kbps", now, 120)),
                                                      ("slowest write ms", BAD,
                                                       self.series("sd", "max_write_us", now, 120, lambda v: v / 1000))],
                       now, 120, 5)
            return
        if self.sd_graph_mode == "rec":
            hist = self.sensors.history.get("sdrec") or [(now, None)]
            window = min(300.0, max(10.0, now - hist[0][0] + 1))  # stretch to the whole recording
            pts = self.series("sdrec", "bytes", now, window, lambda v: v / 1024)
            c.create_text(10, 6, anchor="nw", fill=FG, font=(UI_FONT, 10, "bold"),
                          text=f"Bytes on the card while recording {self.sd_recording or ''}")
            self.graph(c, 8, 26, w - 8, h - 8, [("KB written", RXC, pts)], now, window, 1, " KB")
            return
        if self.sd_graph_mode == "file" and self.sd_file_data:
            fd = self.sd_file_data
            cols = fd["cols"]
            t = cols["t_ms"]
            t0, t1 = t[0], t[-1]
            span = max((t1 - t0) / 1000, 0.5)
            c.create_text(10, 6, anchor="nw", fill=FG, font=(UI_FONT, 10, "bold"),
                          text=f"{fd['path']}: {fd['rows']} rows read back off the card ({span:.1f} s)")

            def ser(name, fn=None):
                vals = cols.get(name, [])
                return [((tt - t0) / 1000, fn(v) if fn else v) for tt, v in zip(t, vals)]
            midy = 26 + (h - 34) / 2
            self.graph(c, 8, 26, w - 8, midy - 3, [("roll", ACCENT, ser("roll_deg")), ("pitch", GOOD, ser("pitch_deg"))],
                       span, span, 10, "°", time_label=False)
            self.graph(c, 8, midy + 3, w - 8, h - 8, [("height (m)", PURPLE, ser("alt_m")),
                                                      ("lidar (m)", RXC, ser("distance_mm", lambda v: v / 1000))],
                       span, span, 0.5, " m", time_label=False)
            c.create_text(w - 12, h - 10, anchor="se", text=f"{span:.1f} s", fill=DIM, font=(UI_FONT, 8))
            return
        c.create_text(w / 2, h / 2, fill=DIM, font=(UI_FONT, 10), justify="center",
                      text="Start a recording to see the bytes going onto the card.\n"
                           "When you stop, the file is read back off the card and plotted here.")

    # ================================================================ close
    def close(self):
        try:
            if self.sd_recording and self.ready():
                self.sd_send("sd rec stop")
            for f in (self.packet_csv, self.log_file, self.ui_log):
                if f:
                    f.close()
        except OSError:
            pass
        self.disconnect()
        self.root.destroy()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port (default: the first Teensy found)")
    args = ap.parse_args()
    root = tk.Tk()
    TestBench(root, args.port)
    root.mainloop()


if __name__ == "__main__":
    main()
