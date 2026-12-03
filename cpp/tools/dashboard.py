"""Teensy sensor dashboard: live readings, plots, settings and the XR1 radio pair.

    double-click tools/dashboard.bat        (or: .venv\\Scripts\\python tools\\dashboard.py)

1. Click "Upload dashboard firmware" the first time (or after changing firmware code).
   It builds and uploads the C++ `dashboard` env with PlatformIO (uploads retry
   automatically) and connects when the board is back.
2. Otherwise it connects to the Teensy by itself on start.

Tabs: Live sensors (cards + 30 s plot), Settings (every parameter, change and apply),
XR1 radio (send test channels from XR1 A to XR1 B and compare), Console (raw lines
and any console command). Every line from the board is saved to
bench_results/dashboard/<date-time>/serial.log.

Needs: Python 3 with tkinter and pyserial (the project's .venv has both).
"""
from __future__ import annotations

import argparse
import os
import queue
import shutil
import subprocess
import sys
import threading
import time
import tkinter as tk
from datetime import datetime
from pathlib import Path
from tkinter import messagebox, ttk

import serial
from serial.tools import list_ports

from dashboard_model import Model

ROOT = Path(__file__).resolve().parents[1]
TEENSY_VID = 0x16C0
CARDS = ["imu", "baro", "airspeed", "range", "gps", "radio_pair"]
UNITS = {
    "pressure_pa": "Pa", "temp_c": "C", "diff_pa": "Pa", "airspeed_mps": "m/s", "distance_mm": "mm",
    "alt_m": "m", "speed_mps": "m/s", "course_deg": "deg", "gx_rps": "rad/s", "gy_rps": "rad/s",
    "gz_rps": "rad/s", "roll_deg": "deg", "pitch_deg": "deg", "yaw_deg": "deg", "rssi_dbm": "dBm",
    "lq": "%", "telemetry_lq": "%", "rc_age_ms": "ms",
}
STALE_S = 3.0


def find_pio() -> str | None:
    exe = shutil.which("pio")
    if exe:
        return exe
    fallback = Path.home() / ".platformio" / "penv" / ("Scripts/pio.exe" if os.name == "nt" else "bin/pio")
    return str(fallback) if fallback.exists() else None


def teensy_ports() -> list[str]:
    return [p.device for p in list_ports.comports() if p.vid == TEENSY_VID]


class Dashboard:
    def __init__(self, root: tk.Tk, port: str | None):
        self.root = root
        self.model = Model()
        self.events: queue.Queue = queue.Queue(20000)  # (kind, text) from worker threads
        self.commands: queue.Queue = queue.Queue(200)  # console commands to send
        self.stop = threading.Event()
        self.worker: threading.Thread | None = None
        self.uploading = False
        self.connected = False
        self.last_params = None
        self.auto_connect_at = time.monotonic() + 0.5  # try once at start
        self.fixed_port = port

        root.title("Teensy 4.1 sensor dashboard")
        root.geometry("1250x850")
        self._build_top_bar(port)
        tabs = ttk.Notebook(root)
        tabs.pack(fill="both", expand=True, padx=10, pady=(0, 10))
        self._build_live(tabs)
        self._build_settings(tabs)
        self._build_radio(tabs)
        self._build_console(tabs)
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.tick()

    # ------------------------------------------------------------------ layout
    def _build_top_bar(self, port):
        top = ttk.Frame(self.root, padding=10)
        top.pack(fill="x")
        self.port = ttk.Combobox(top, width=16)
        self.port.pack(side="left")
        ttk.Button(top, text="Refresh ports", command=self.refresh_ports).pack(side="left", padx=4)
        self.connect_button = ttk.Button(top, text="Connect", command=self.toggle_connection)
        self.connect_button.pack(side="left", padx=4)
        self.upload_button = ttk.Button(top, text="Upload dashboard firmware", command=self.upload)
        self.upload_button.pack(side="left", padx=12)
        self.status = tk.StringVar(value="Disconnected")
        ttk.Label(top, textvariable=self.status).pack(side="left", padx=8)
        self.identity = tk.StringVar(value="")
        self.identity_label = tk.Label(self.root, textvariable=self.identity, anchor="w", padx=12)
        self.identity_label.pack(fill="x")
        self.refresh_ports()
        if port:
            self.port.set(port)

    def _build_live(self, tabs):
        live = ttk.Frame(tabs)
        tabs.add(live, text="Live sensors")
        self.cards = {}
        for i, stream in enumerate(CARDS):
            box = ttk.LabelFrame(live, text=stream.upper().replace("_", " "), padding=6)
            box.grid(row=i // 3, column=i % 3, sticky="nsew", padx=4, pady=4)
            label = tk.Label(box, text="No data", anchor="nw", justify="left", font=("Consolas", 10), height=14)
            label.pack(fill="both", expand=True)
            self.cards[stream] = label
        for col in range(3):
            live.columnconfigure(col, weight=1)
        bar = ttk.Frame(live)
        bar.grid(row=2, column=0, columnspan=3, sticky="ew", padx=4)
        ttk.Label(bar, text="Plot (last 30 s):").pack(side="left")
        self.plot_choice = ttk.Combobox(bar, state="readonly", width=36)
        self.plot_choice.pack(side="left", padx=8)
        self.canvas = tk.Canvas(live, background="#152131", height=230, highlightthickness=0)
        self.canvas.grid(row=3, column=0, columnspan=3, sticky="nsew", padx=4, pady=6)
        live.rowconfigure(3, weight=1)

    def _build_settings(self, tabs):
        page = ttk.Frame(tabs)
        tabs.add(page, text="Settings")
        ttk.Label(page, padding=8, text="Pick a parameter, type a value, Apply. Changes are in RAM only. "
                  "If the reply says 'applies after restart', restart that device below.").pack(anchor="w")
        self.tree = ttk.Treeview(page, columns=("value", "min", "max", "flags", "help"), show="tree headings")
        self.tree.heading("#0", text="parameter")
        self.tree.column("#0", width=210)
        for name, width in [("value", 90), ("min", 80), ("max", 80), ("flags", 80), ("help", 520)]:
            self.tree.heading(name, text=name)
            self.tree.column(name, width=width)
        self.tree.pack(fill="both", expand=True, padx=8)
        self.tree.bind("<<TreeviewSelect>>", self.select_param)
        row = ttk.Frame(page, padding=8)
        row.pack(fill="x")
        self.value = ttk.Entry(row, width=18)
        self.value.pack(side="left")
        self.value.bind("<Return>", lambda e: self.apply_param())
        ttk.Button(row, text="Apply", command=self.apply_param).pack(side="left", padx=6)
        ttk.Button(row, text="Reload list", command=lambda: self.send("params")).pack(side="left")
        ttk.Label(row, text="   Restart device:").pack(side="left")
        self.device = ttk.Combobox(row, values=["imu", "baro", "airspeed", "range", "gps", "all"],
                                   state="readonly", width=10)
        self.device.set("imu")
        self.device.pack(side="left", padx=4)
        ttk.Button(row, text="Restart", command=lambda: self.send("restart " + self.device.get())).pack(side="left")
        self.settings_reply = tk.StringVar(value="")
        ttk.Label(page, textvariable=self.settings_reply, padding=8).pack(anchor="w")

    def _build_radio(self, tabs):
        page = ttk.Frame(tabs)
        tabs.add(page, text="XR1 radio")
        ttk.Label(page, padding=10, justify="left", text=(
            "XR1 A on pins 16/17 (flashed as transmitter) sends CRSF channels over the air to XR1 B on pins 0/1.\n"
            "'Start pattern' moves channels 1, 2 and 4 by itself; 'Start manual' sends the slider values.\n"
            "Throttle (ch 3) and AUX1 (arm) always stay low. Press STOP TX when you're done.")).pack(anchor="w")
        buttons = ttk.Frame(page, padding=(10, 0))
        buttons.pack(anchor="w")
        self.radio_buttons = []
        for title, cmds in [("Start pattern", ["set demo.pattern 1", "set demo.radio_tx 1"]),
                            ("Start manual", ["set demo.pattern 0", "set demo.radio_tx 1"]),
                            ("One packet", ["radio_once"]),
                            ("STOP TX", ["set demo.radio_tx 0"])]:
            b = ttk.Button(buttons, text=title, command=lambda c=cmds: self.send_many(c))
            b.pack(side="left", padx=4, pady=6)
            self.radio_buttons.append(b)
        for ch in (1, 2, 4):
            row = ttk.Frame(page, padding=(10, 2))
            row.pack(fill="x")
            ttk.Label(row, text=f"Channel {ch} (us)", width=16).pack(side="left")
            var = tk.IntVar(value=1500)
            tk.Scale(row, from_=1000, to=2000, orient="horizontal", variable=var, length=500).pack(side="left")
            b = ttk.Button(row, text="Send", command=lambda n=ch, v=var: self.send(f"set demo.ch{n}_us {v.get()}"))
            b.pack(side="left", padx=6)
            self.radio_buttons.append(b)
        self.radio_text = tk.StringVar(value="No radio data")
        ttk.Label(page, textvariable=self.radio_text, font=("Consolas", 11), padding=12,
                  justify="left").pack(anchor="w")

    def _build_console(self, tabs):
        page = ttk.Frame(tabs)
        tabs.add(page, text="Console")
        self.log = tk.Text(page, height=25, font=("Consolas", 10))
        self.log.pack(fill="both", expand=True, padx=8, pady=8)
        row = ttk.Frame(page, padding=8)
        row.pack(fill="x")
        for command in ["hello", "status", "params", "help"]:
            ttk.Button(row, text=command, command=lambda c=command: self.send(c)).pack(side="left")
        ttk.Label(row, text="   Command:").pack(side="left")
        self.command_entry = ttk.Entry(row, width=40)
        self.command_entry.pack(side="left", padx=4)
        self.command_entry.bind("<Return>", lambda e: self.send_typed())
        ttk.Button(row, text="Send", command=self.send_typed).pack(side="left")
        self.show_data = tk.BooleanVar(value=False)
        ttk.Checkbutton(row, text="show data lines too", variable=self.show_data).pack(side="left", padx=12)

    # ------------------------------------------------------------------ connection
    def refresh_ports(self):
        ports = list_ports.comports()
        self.port["values"] = [p.device for p in ports]
        teensy = teensy_ports()
        if teensy:
            self.port.set(teensy[0])
        elif ports and not self.port.get():
            self.port.set(ports[0].device)

    def toggle_connection(self):
        if self.worker and self.worker.is_alive():
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        if self.uploading or (self.worker and self.worker.is_alive()):
            return
        port = self.port.get()
        if not port:
            self.status.set("No serial port: plug in the Teensy and press Refresh ports")
            return
        self.model = Model()
        self.last_params = None
        self.tree.delete(*self.tree.get_children())
        self.stop.clear()
        self.worker = threading.Thread(target=self.serial_worker, args=(port,), daemon=True)
        self.worker.start()
        self.status.set(f"Connecting to {port} ...")

    def disconnect(self, wait=False):
        self.stop.set()
        if wait and self.worker:
            self.worker.join(timeout=3)

    def serial_worker(self, port: str):
        folder = ROOT / "bench_results" / "dashboard" / datetime.now().strftime("%Y%m%d-%H%M%S")
        folder.mkdir(parents=True, exist_ok=True)
        try:
            with serial.Serial(port, 115200, timeout=0.05, write_timeout=1) as link, \
                    (folder / "serial.log").open("w", encoding="utf-8") as capture:
                self.events.put(("state", f"Connected {port}"))
                link.write(b"hello\nschema\nparams\nlog on\n")
                pending = b""
                while not self.stop.is_set():
                    while not self.commands.empty():
                        command = self.commands.get_nowait()
                        link.write((command + "\n").encode("ascii", errors="replace"))
                        capture.write("> " + command + "\n")
                    pending += link.read(min(max(link.in_waiting, 1), 8192))
                    while b"\n" in pending:
                        raw, pending = pending.split(b"\n", 1)
                        line = raw.decode("utf-8", errors="replace").strip()
                        capture.write(line + "\n")
                        try:
                            self.events.put_nowait(("line", line))
                        except queue.Full:
                            pass  # the window fell behind: drop live lines, the capture keeps them
                    if len(pending) > 16384:
                        pending = b""
                if self.model.dashboard:
                    link.write(b"set demo.radio_tx 0\n")  # never leave XR1 A transmitting
        except Exception as error:  # port vanished, busy, ...
            self.events.put(("error", f"{port}: {error}"))
        finally:
            self.events.put(("state", "Disconnected"))

    def upload(self):
        if self.uploading:
            return
        pio = find_pio()
        if not pio:
            messagebox.showerror("PlatformIO not found", "Install PlatformIO (pip install platformio) or add pio to PATH.")
            return
        self.uploading = True
        self.disconnect(wait=True)
        self.upload_button.config(state="disabled")
        self.status.set("Building and uploading the dashboard firmware (retries automatically) ...")
        threading.Thread(target=self.upload_worker, args=(pio,), daemon=True).start()

    def upload_worker(self, pio: str):
        cmd = [pio, "run", "-e", "dashboard", "-t", "upload"]
        self.events.put(("log", "> " + " ".join(cmd)))
        try:
            proc = subprocess.Popen(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    text=True, errors="replace",
                                    creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            for line in proc.stdout:
                self.events.put(("log", line.rstrip()))
            ok = proc.wait() == 0
        except OSError as error:
            self.events.put(("log", f"upload failed to start: {error}"))
            ok = False
        self.events.put(("uploaded", "ok" if ok else "failed"))

    # ------------------------------------------------------------------ commands
    def send(self, command: str):
        if not self.connected:
            self.status.set("Not connected")
            return
        try:
            self.commands.put_nowait(command)
        except queue.Full:
            messagebox.showerror("Busy", "Too many commands waiting")

    def send_many(self, commands):
        for c in commands:
            self.send(c)

    def send_typed(self):
        text = self.command_entry.get().strip()
        if text:
            self.send(text)
            self.command_entry.delete(0, "end")

    def select_param(self, _event=None):
        selected = self.tree.selection()
        if selected and selected[0] in self.model.params:
            self.value.delete(0, "end")
            self.value.insert(0, self.model.params[selected[0]][0])

    def apply_param(self):
        try:
            name = self.tree.selection()[0]
            self.send(self.model.validate(name, self.value.get()))
        except IndexError:
            messagebox.showerror("Pick a parameter", "Select a parameter in the list first.")
        except ValueError as error:
            messagebox.showerror("Invalid value", str(error))

    def append_log(self, line: str):
        self.log.insert("end", line + "\n")
        if int(self.log.index("end-1c").split(".")[0]) > 800:
            self.log.delete("1.0", "201.0")
        self.log.see("end")

    def close(self):
        self.disconnect(wait=True)
        self.root.destroy()

    # ------------------------------------------------------------------ refresh (10 Hz)
    def tick(self):
        self.handle_events()
        now = time.monotonic()
        if not self.connected and not self.uploading and self.auto_connect_at and now >= self.auto_connect_at:
            self.auto_connect_at = 0
            if not self.fixed_port:
                self.refresh_ports()
            if self.fixed_port or teensy_ports():
                self.connect()
        self.connect_button.config(text="Disconnect" if self.connected else "Connect")
        self.update_identity()
        self.update_cards(now)
        self.update_params()
        self.update_radio(now)
        self.draw_plot(now)
        self.root.after(100, self.tick)

    def handle_events(self):
        for _ in range(6000):
            try:
                kind, text = self.events.get_nowait()
            except queue.Empty:
                return
            if kind == "line":
                is_data = self.model.feed(text)
                if text.startswith("#ok") or text.startswith("#error"):
                    self.settings_reply.set(text)
                reply = text.startswith("#") and not text.startswith(("#schema", "#param,"))
                if reply or (self.show_data.get() and is_data):
                    self.append_log(text)
            elif kind == "state":
                self.connected = text.startswith("Connected")
                if not self.uploading:
                    self.status.set(text)
            elif kind == "log":
                self.append_log(text)
            elif kind == "uploaded":
                self.uploading = False
                self.upload_button.config(state="normal")
                if text == "ok":
                    self.status.set("Uploaded. Waiting for the board ...")
                    self.auto_connect_at = time.monotonic() + 2.0
                else:
                    self.status.set("Upload failed (see Console). If the loader waits, press the Teensy's button.")
            else:
                self.append_log("ERROR: " + text)

    def update_identity(self):
        if not self.connected:
            self.identity.set("Not connected. Click Connect, or Upload dashboard firmware if the board runs something else.")
            self.identity_label.config(fg="#8c4d00")
        elif self.model.identity == "Waiting for hello":
            self.identity.set("Connected, waiting for the board to say hello ...")
            self.identity_label.config(fg="#555555")
        elif not self.model.dashboard:
            self.identity.set(f"Board runs '{self.model.identity}', not the dashboard firmware: "
                              "click 'Upload dashboard firmware' to see every sensor.")
            self.identity_label.config(fg="#a00000")
        else:
            self.identity.set(f"{self.model.identity}  |  sensors only, no actuator outputs")
            self.identity_label.config(fg="#173b51")

    def update_cards(self, now: float):
        choices = []
        for stream, label in self.cards.items():
            item = self.model.latest.get(stream)
            health = self.model.health.get(stream)
            lines = []
            if health:
                h = health[1]
                lines.append(f"{h.get('state')}  {h.get('rate_hz', 0):g} Hz  errors {h.get('errors', 0):g}")
            if not item:
                label.config(text="\n".join(lines + ["No data yet"]), fg="#8c4d00")
                continue
            stamp, data = item
            stale = not self.connected or now - stamp > STALE_S
            lines.insert(0, f"STALE ({now - stamp:.0f} s old)" if stale else "LIVE")
            if stream == "gps" and not data.get("fix"):
                lines.append("no position fix (needs sky view)")
            for key, val in data.items():
                if key.startswith("t_"):
                    continue
                if isinstance(val, float):
                    choices.append(f"{stream}.{key}")
                    lines.append(f"{key:14} {val:.6g} {UNITS.get(key, '')}")
                else:
                    lines.append(f"{key:14} {val}")
            label.config(text="\n".join(lines[:15]), fg="#777777" if stale else "#173b51")
        current = self.plot_choice.get()
        self.plot_choice["values"] = sorted(set(choices))
        if not current and choices:
            self.plot_choice.set("imu.roll_deg" if "imu.roll_deg" in choices else choices[0])

    def update_params(self):
        signature = repr(self.model.params)
        if signature == self.last_params:
            return
        self.last_params = signature
        for name, p in self.model.params.items():
            if self.tree.exists(name):
                self.tree.item(name, values=p)
            else:
                self.tree.insert("", "end", iid=name, text=name, values=p)

    def update_radio(self, now: float):
        state = "normal" if self.connected and self.model.dashboard else "disabled"
        for b in self.radio_buttons:
            b.config(state=state)
        lines = []
        for title, stream in [("Link (from both XR1s)", "radio_pair"), ("Channels received by XR1 B", "radio_rc")]:
            item = self.model.latest.get(stream)
            if item:
                lines.append(f"{title}  ({now - item[0]:.1f} s ago)")
                for k, v in item[1].items():
                    if isinstance(v, float) and not k.startswith("t_"):
                        lines.append(f"   {k:14} {v:g} {UNITS.get(k, '')}")
        self.radio_text.set("\n".join(lines) or "No radio data yet (needs the dashboard firmware)")

    def draw_plot(self, now: float):
        c = self.canvas
        c.delete("all")
        choice = self.plot_choice.get()
        if "." not in choice:
            return
        stream, field = choice.split(".", 1)
        points = [(t, d[field]) for t, d in self.model.history[stream]
                  if t >= now - 30 and isinstance(d.get(field), float)]
        w, h = max(c.winfo_width(), 100), max(c.winfo_height(), 80)
        if len(points) < 2:
            c.create_text(10, 12, anchor="nw", fill="white", text=f"{choice}: waiting for data")
            return
        lo, hi = min(v for _, v in points), max(v for _, v in points)
        pad = max((hi - lo) * 0.1, abs(hi) * 1e-5, 1e-4)
        lo, hi = lo - pad, hi + pad
        c.create_text(10, 12, anchor="nw", fill="white",
                      text=f"{choice}   latest {points[-1][1]:.6g} {UNITS.get(field, '')}   "
                           f"range {lo:.6g} .. {hi:.6g}")
        coords = []
        for t, v in points:
            coords += [12 + (t - (now - 30)) / 30 * (w - 24), h - 20 - (v - lo) / (hi - lo) * (h - 60)]
        c.create_line(*coords, fill="#51dbc9", width=2)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port (default: the Teensy)")
    args = ap.parse_args()
    root = tk.Tk()
    Dashboard(root, args.port)
    root.mainloop()


if __name__ == "__main__":
    sys.exit(main())
