"""UAV Ground Control Station & PID Tuning Utility (USB + Wi-Fi UDP).

Author: VU MINH TUAN
Project: AI-VISION-FPV-UAV

Desktop Ground Control Station (GCS) for `firmware/FlightControlWiFi` (250Hz PID)
and `tests/04_motor_esc_test` (bench spin test) inside the 3m x 3m x 3m cage.

Features:
  - Transport switch: USB Serial (COM9) or Wi-Fi SoftAP UDP (192.168.4.1:4210)
  - Strict ARM / DISARM safety interlock (Throttle locked until ARMED at 0%)
  - Global EMERGENCY STOP bound to [SPACE] and [ESC]
  - Flight PID mode + Bench motor selector (ALL 4, M1..M4)
  - Live Per-Motor Trim (M1..M4 us), Level Trim (Roll/Pitch deg), ESC Cap & PID tuning
  - Live 60 FPS 3D CAD simulation with spinning rotor rings & M1-M4 PWM bars
"""

import argparse
from collections import deque
from datetime import datetime
import math
import queue
import re
import socket
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

import serial
import serial.tools.list_ports

TLM_RE = re.compile(
    r"TLM,arm=(\d+),r=([-+]?\d*\.?\d+),p=([-+]?\d*\.?\d+),yr=([-+]?\d*\.?\d+),"
    r"m1=(\d+),m2=(\d+),m3=(\d+),m4=(\d+)"
)

MAX_SAMPLES = 260
YAW_DEADBAND_DPS = 0.25
SIGNAL_TIMEOUT_SEC = 1.2
ESC_MIN_US = 1000
BENCH_MAX_US = 1350

# Restrained precision instrument palette
BG_APP = "#EFF2F6"
BG_PANEL = "#FFFFFF"
BORDER_COLOR = "#CBD5E1"
GRID_MAJOR = "#E2E8F0"
GRID_ZERO = "#94A3B8"
TEXT_MAIN = "#0F172A"
TEXT_MUTED = "#475569"

TRACE_ROLL = "#1D4ED8"
TRACE_PITCH = "#B91C1C"
TRACE_YAW = "#0F766E"
COLOR_ARMED = "#15803D"
COLOR_KILL = "#B91C1C"


def find_esp32_port() -> str | None:
    """Auto-detect a connected CP210x / CH340 / USB-UART COM port."""
    ports = list(serial.tools.list_ports.comports())
    keywords = ("CP210", "SILICON LABS", "CH340", "USB-SERIAL", "UART")
    for p in ports:
        desc = f"{p.description} {p.manufacturer or ''}".upper()
        if any(k in desc for k in keywords):
            return p.device
    return ports[0].device if ports else None


def parse_tlm_packet(line: str) -> dict[str, float] | None:
    """Parse `TLM,arm=...,r=...,p=...,yr=...,m1=...,m2=...,m3=...,m4=...`."""
    m = TLM_RE.search(line)
    if not m:
        return None
    return {
        "arm": int(m.group(1)),
        "roll": float(m.group(2)),
        "pitch": float(m.group(3)),
        "rate_yaw": float(m.group(4)),
        "m1": int(m.group(5)),
        "m2": int(m.group(6)),
        "m3": int(m.group(7)),
        "m4": int(m.group(8)),
    }


def rotate_point_3d(
    x: float, y: float, z: float, roll_deg: float, pitch_deg: float, yaw_deg: float
) -> tuple[float, float, float]:
    """Rotate a 3D body point (X forward, Y left, Z up) into world frame."""
    r = math.radians(roll_deg)
    p = math.radians(-pitch_deg)
    yw = math.radians(yaw_deg)

    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(yw), math.sin(yw)

    y1 = y * cr - z * sr
    z1 = y * sr + z * cr
    x1 = x

    x2 = x1 * cp + z1 * sp
    z2 = -x1 * sp + z1 * cp
    y2 = y1

    x3 = x2 * cy - y2 * sy
    y3 = x2 * sy + y2 * cy
    return x3, y3, z2


def project_iso(
    wx: float,
    wy: float,
    wz: float,
    cx: float,
    cy: float,
    scale: float,
    elev_deg: float = 24.0,
    azim_deg: float = -148.0,
) -> tuple[float, float, float]:
    """Fast 3D-to-2D perspective projection for Tkinter Canvas."""
    az = math.radians(azim_deg)
    el = math.radians(elev_deg)
    x_cam = -wx * math.sin(az) + wy * math.cos(az)
    y_depth = wx * math.cos(az) + wy * math.sin(az)
    z_cam = wz * math.cos(el) - y_depth * math.sin(el)
    depth = wz * math.sin(el) + y_depth * math.cos(el)

    persp = 4.5 / (4.5 - depth * 0.32)
    return cx + x_cam * scale * persp, cy - z_cam * scale * persp, depth


class LinkManager:
    """Thread-safe dual transport (USB Serial or Wi-Fi UDP) for GCS <-> ESP32."""

    def __init__(self, rx_queue: queue.Queue) -> None:
        self.rx_queue = rx_queue
        self._lock = threading.Lock()
        self._mode = "USB"
        self._port = ""
        self._baud = 115200
        self._udp_ip = "192.168.4.1"
        self._udp_port = 4210

        self._ser: serial.Serial | None = None
        self._sock: socket.socket | None = None
        self._running = False
        self._thread: threading.Thread | None = None

    def start_usb(self, port: str, baud: int = 115200) -> None:
        self.stop()
        self._mode = "USB"
        self._port = port
        self._baud = baud
        self._running = True
        self._thread = threading.Thread(target=self._usb_loop, daemon=True)
        self._thread.start()

    def start_udp(self, ip: str = "192.168.4.1", port: int = 4210) -> None:
        self.stop()
        self._mode = "UDP"
        self._udp_ip = ip
        self._udp_port = port
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.settimeout(0.05)
            sock.bind(("0.0.0.0", 0))
            self._sock = sock
            self._running = True
            self.rx_queue.put(("log", f"UDP link ready -> {ip}:{port}"))
            self._thread = threading.Thread(target=self._udp_loop, daemon=True)
            self._thread.start()
        except OSError as exc:
            self.rx_queue.put(("log", f"UDP error: {exc}"))

    def stop(self) -> None:
        self._running = False
        with self._lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
            if self._sock is not None:
                try:
                    self._sock.close()
                except Exception:
                    pass
                self._sock = None

    def send_line(self, text: str) -> None:
        payload = (text.strip() + "\n").encode("utf-8")
        with self._lock:
            if self._mode == "USB" and self._ser is not None:
                try:
                    self._ser.write(payload)
                except (serial.SerialException, OSError):
                    pass
            elif self._mode == "UDP" and self._sock is not None:
                try:
                    self._sock.sendto(payload, (self._udp_ip, self._udp_port))
                except OSError:
                    pass

    def _usb_loop(self) -> None:
        buf = ""
        while self._running:
            if self._ser is None:
                try:
                    s = serial.Serial(self._port, self._baud, timeout=0.05)
                    with self._lock:
                        self._ser = s
                    buf = ""
                    self.rx_queue.put(("log", f"USB connected: {self._port} @ {self._baud}"))
                except serial.SerialException as exc:
                    self.rx_queue.put(("log", f"Waiting for {self._port}: {exc}"))
                    time.sleep(1.0)
                    continue

            try:
                waiting = self._ser.in_waiting
                data = self._ser.read(waiting if waiting > 0 else 1)
                if not data:
                    continue
                buf += data.decode("utf-8", errors="ignore")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    line = line.strip()
                    if line:
                        self.rx_queue.put(("line", line))
            except (serial.SerialException, OSError) as exc:
                self.rx_queue.put(("log", f"USB disconnected: {exc}"))
                with self._lock:
                    if self._ser is not None:
                        try:
                            self._ser.close()
                        except Exception:
                            pass
                        self._ser = None
                time.sleep(0.8)

    def _udp_loop(self) -> None:
        while self._running and self._sock is not None:
            try:
                data, _ = self._sock.recvfrom(1024)
                for line in data.decode("utf-8", errors="ignore").splitlines():
                    line = line.strip()
                    if line:
                        self.rx_queue.put(("line", line))
            except socket.timeout:
                continue
            except OSError:
                break


class FlightGcsApp:
    """Ground Control Station with ARM lock, Emergency Kill, Trim/PID Tuning, and 3D Sim."""

    def __init__(self, root: tk.Tk, default_port: str) -> None:
        self.root = root
        self.rx_queue: queue.Queue = queue.Queue()
        self.link = LinkManager(self.rx_queue)

        # Control states
        self.req_armed = False
        self.esp_armed = 0
        self.thr_pct = tk.DoubleVar(value=0.0)
        self.roll_cmd = tk.DoubleVar(value=0.0)
        self.pitch_cmd = tk.DoubleVar(value=0.0)
        self.yaw_cmd = tk.DoubleVar(value=0.0)
        self.motor_target = tk.StringVar(value="Flight PID")
        self.transport_var = tk.StringVar(
            value=f"USB ({default_port})" if default_port else "Wi-Fi UDP (192.168.4.1)"
        )

        # Tuning parameters (matched to FlightControlWiFi defaults)
        self.trim_m = [tk.DoubleVar(value=0.0) for _ in range(4)]
        self.lvl_roll = tk.DoubleVar(value=0.0)
        self.lvl_pitch = tk.DoubleVar(value=0.0)
        self.esc_cap_us = tk.IntVar(value=1600)
        self.yaw_sign = tk.IntVar(value=-1)

        self.rate_p = tk.DoubleVar(value=0.625)
        self.rate_i = tk.DoubleVar(value=2.100)
        self.rate_d = tk.DoubleVar(value=0.0088)
        self.angle_p = tk.DoubleVar(value=2.20)
        self.angle_i = tk.DoubleVar(value=0.50)
        self.yaw_p = tk.DoubleVar(value=4.00)
        self.yaw_i = tk.DoubleVar(value=3.30)

        # Telemetry states echoed from ESP32
        self.roll = 0.0
        self.pitch = 0.0
        self.rate_yaw = 0.0
        self.yaw_est = 0.0
        self.motors_us = [1000, 1000, 1000, 1000]
        self.rotor_phase = [0.0, 0.0, 0.0, 0.0]

        self.last_rx_time = 0.0
        self.last_tx_time = 0.0
        self.rx_timestamps: deque[float] = deque(maxlen=40)
        self.roll_hist: deque[float] = deque(maxlen=MAX_SAMPLES)
        self.pitch_hist: deque[float] = deque(maxlen=MAX_SAMPLES)
        self.m_hist: list[deque[int]] = [deque(maxlen=MAX_SAMPLES) for _ in range(4)]

        self._apply_theme()
        self._build_ui(default_port)
        self._bind_keys()

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        if default_port:
            self.link.start_usb(default_port, 115200)
        else:
            self.link.start_udp("192.168.4.1", 4210)
        self._tick()

    def _apply_theme(self) -> None:
        style = ttk.Style()
        for theme in ("vista", "clam", "default"):
            if theme in style.theme_names():
                style.theme_use(theme)
                break

    def _build_ui(self, default_port: str) -> None:
        self.root.title("UAV Ground Control Station (GCS) — Author: VU MINH TUAN")
        self.root.geometry("1280x780")
        self.root.minsize(1120, 660)
        self.root.configure(bg=BG_APP)

        # Top Toolbar
        toolbar = tk.Frame(self.root, bg=BG_PANEL, height=44, highlightbackground=BORDER_COLOR, highlightthickness=1)
        toolbar.pack(side=tk.TOP, fill=tk.X, padx=8, pady=(8, 6))
        toolbar.pack_propagate(False)

        tk.Label(
            toolbar, text="Author: VU MINH TUAN", bg=BG_PANEL, fg=TEXT_MAIN, font=("Segoe UI", 9, "bold")
        ).pack(side=tk.LEFT, padx=(10, 10))
        tk.Frame(toolbar, bg=BORDER_COLOR, width=1, height=24).pack(side=tk.LEFT, padx=2)

        self.lbl_link = tk.Label(
            toolbar, text="LINK: WAITING", bg=BG_PANEL, fg="#B45309", font=("Segoe UI", 9, "bold")
        )
        self.lbl_link.pack(side=tk.LEFT, padx=(10, 10))

        self.lbl_hz = tk.Label(toolbar, text="0.0 Hz", bg=BG_PANEL, fg=TEXT_MUTED, font=("Consolas", 9))
        self.lbl_hz.pack(side=tk.LEFT, padx=(0, 10))
        tk.Frame(toolbar, bg=BORDER_COLOR, width=1, height=24).pack(side=tk.LEFT, padx=2)

        tk.Label(toolbar, text="Link:", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=(8, 4))
        opts = ([f"USB ({default_port})"] if default_port else []) + ["Wi-Fi UDP (192.168.4.1)"]
        self.cmb_link = ttk.Combobox(toolbar, textvariable=self.transport_var, values=opts, state="readonly", width=22)
        self.cmb_link.pack(side=tk.LEFT, padx=4)
        ttk.Button(toolbar, text="Connect", command=self._reconnect_link).pack(side=tk.LEFT, padx=4)

        self.btn_kill = tk.Button(
            toolbar,
            text="EMERGENCY STOP [SPACE]",
            bg=COLOR_KILL,
            fg="#FFFFFF",
            activebackground="#991B1B",
            activeforeground="#FFFFFF",
            font=("Segoe UI", 9, "bold"),
            relief=tk.FLAT,
            padx=14,
            pady=4,
            cursor="hand2",
            command=self._emergency_kill,
        )
        self.btn_kill.pack(side=tk.RIGHT, padx=(6, 10))
        ttk.Button(toolbar, text="Zero Yaw", command=self._zero_yaw).pack(side=tk.RIGHT, padx=4)

        # Main 3-Column Workspace
        main = tk.Frame(self.root, bg=BG_APP)
        main.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))

        # COLUMN 1: Tabbed Control & Tuning Panel (~360px)
        left_wrap = tk.Frame(main, bg=BG_PANEL, width=360, highlightbackground=BORDER_COLOR, highlightthickness=1)
        left_wrap.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 6))
        left_wrap.pack_propagate(False)

        nb = ttk.Notebook(left_wrap)
        nb.pack(fill=tk.BOTH, expand=True, padx=6, pady=6)

        tab_flight = tk.Frame(nb, bg=BG_PANEL)
        tab_tune = tk.Frame(nb, bg=BG_PANEL)
        nb.add(tab_flight, text=" Flight & Throttle ")
        nb.add(tab_tune, text=" Motor Trim & PID ")

        self._build_flight_tab(tab_flight)
        self._build_tune_tab(tab_tune)

        # COLUMN 2: Live 3D CAD Simulator + Motor Output Bars
        sim_panel = tk.Frame(main, bg=BG_PANEL, width=410, highlightbackground=BORDER_COLOR, highlightthickness=1)
        sim_panel.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 6))
        sim_panel.pack_propagate(False)

        tk.Label(
            sim_panel, text="LIVE 3D AIRFRAME & ROTOR SIMULATION", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 8, "bold")
        ).pack(anchor=tk.W, padx=10, pady=(10, 4))

        self.sim_canvas = tk.Canvas(
            sim_panel, width=388, height=310, bg="#FAFBFC", highlightbackground=BORDER_COLOR, highlightthickness=1
        )
        self.sim_canvas.pack(padx=10, pady=(0, 8))

        tk.Label(
            sim_panel, text="ACTUAL ESC OUTPUTS (ECHOED FROM ESP32)", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 8, "bold")
        ).pack(anchor=tk.W, padx=10, pady=(2, 4))

        self.motor_bars_canvas = tk.Canvas(
            sim_panel, width=388, height=170, bg="#FAFBFC", highlightbackground=BORDER_COLOR, highlightthickness=1
        )
        self.motor_bars_canvas.pack(padx=10, pady=(0, 8))

        self.lbl_att_nums = tk.Label(
            sim_panel,
            text="Roll: +0.00°   Pitch: +0.00°   YawRate: +0.00°/s",
            bg=BG_PANEL,
            fg=TEXT_MAIN,
            font=("Consolas", 9, "bold"),
        )
        self.lbl_att_nums.pack(pady=(2, 8))

        # COLUMN 3: Telemetry Oscilloscopes
        scope_panel = tk.Frame(main, bg=BG_PANEL, highlightbackground=BORDER_COLOR, highlightthickness=1)
        scope_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self.plot_ang_canvas = tk.Canvas(scope_panel, bg=BG_PANEL, highlightthickness=0)
        self.plot_ang_canvas.pack(fill=tk.BOTH, expand=True, padx=6, pady=(6, 2))

        tk.Frame(scope_panel, bg=BORDER_COLOR, height=1).pack(fill=tk.X, padx=10)

        self.plot_esc_canvas = tk.Canvas(scope_panel, bg=BG_PANEL, highlightthickness=0)
        self.plot_esc_canvas.pack(fill=tk.BOTH, expand=True, padx=6, pady=(2, 6))

    def _build_flight_tab(self, parent: tk.Frame) -> None:
        tk.Label(
            parent, text="1. POWER / ARM SAFETY INTERLOCK", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 8, "bold")
        ).pack(anchor=tk.W, padx=10, pady=(8, 4))

        arm_box = tk.Frame(parent, bg="#F8FAFC", highlightbackground=BORDER_COLOR, highlightthickness=1)
        arm_box.pack(fill=tk.X, padx=10, pady=(0, 8))

        self.lbl_arm_state = tk.Label(
            arm_box, text="STATE: DISARMED (MOTORS LOCKED)", bg="#F8FAFC", fg=COLOR_KILL, font=("Consolas", 9, "bold")
        )
        self.lbl_arm_state.pack(pady=(8, 6))

        self.btn_arm = tk.Button(
            arm_box,
            text="ENABLE ARM (UNLOCK MOTORS)",
            bg="#334155",
            fg="#FFFFFF",
            font=("Segoe UI", 9, "bold"),
            relief=tk.FLAT,
            pady=6,
            cursor="hand2",
            command=self._toggle_arm,
        )
        self.btn_arm.pack(fill=tk.X, padx=10, pady=(0, 8))

        tk.Label(
            parent, text="2. CONTROL MODE", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 8, "bold")
        ).pack(anchor=tk.W, padx=10, pady=(2, 4))

        mode_box = tk.Frame(parent, bg=BG_PANEL)
        mode_box.pack(fill=tk.X, padx=10, pady=(0, 8))
        ttk.Combobox(
            mode_box,
            textvariable=self.motor_target,
            values=["Flight PID", "ALL 4", "M1 FR", "M2 RR", "M3 RL", "M4 FL"],
            state="readonly",
            width=18,
        ).pack(side=tk.LEFT)
        tk.Label(mode_box, text="(Flight PID = Auto-Level)", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 8)).pack(
            side=tk.LEFT, padx=8
        )

        tk.Label(
            parent, text="3. THROTTLE CONTROL (W / S KEYS)", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 8, "bold")
        ).pack(anchor=tk.W, padx=10, pady=(2, 4))

        thr_box = tk.Frame(parent, bg="#F8FAFC", highlightbackground=BORDER_COLOR, highlightthickness=1)
        thr_box.pack(fill=tk.X, padx=10, pady=(0, 8))

        self.lbl_thr_readout = tk.Label(
            thr_box, text="0 %  (1000 us)", bg="#F8FAFC", fg=TEXT_MAIN, font=("Consolas", 13, "bold")
        )
        self.lbl_thr_readout.pack(pady=(6, 2))

        self.scl_thr = tk.Scale(
            thr_box,
            from_=0,
            to=100,
            orient=tk.HORIZONTAL,
            variable=self.thr_pct,
            showvalue=False,
            bg="#F8FAFC",
            highlightthickness=0,
            length=280,
            state=tk.DISABLED,
        )
        self.scl_thr.pack(padx=12, pady=2)

        btn_step_row = tk.Frame(thr_box, bg="#F8FAFC")
        btn_step_row.pack(fill=tk.X, padx=8, pady=(4, 8))
        for label, delta in (("-5%", -5), ("-1%", -1), ("0%", None), ("+1%", 1), ("+5%", 5)):
            cmd = (lambda: self._set_thr(0)) if delta is None else (lambda d=delta: self._step_thr(d))
            ttk.Button(btn_step_row, text=label, width=5, command=cmd).pack(side=tk.LEFT, padx=2, expand=True)

        tk.Label(
            parent, text="4. ATTITUDE INPUT (ARROWS & A/D)", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 8, "bold")
        ).pack(anchor=tk.W, padx=10, pady=(2, 2))

        stick_box = tk.Frame(parent, bg="#F8FAFC", highlightbackground=BORDER_COLOR, highlightthickness=1)
        stick_box.pack(fill=tk.X, padx=10, pady=(0, 8))
        self.lbl_stick = tk.Label(
            stick_box,
            text="Roll: 0  |  Pitch: 0  |  Yaw: 0",
            bg="#F8FAFC",
            fg=TEXT_MUTED,
            font=("Consolas", 9),
        )
        self.lbl_stick.pack(pady=6)

        tk.Label(
            parent, text="CONSOLE LOG", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 8, "bold")
        ).pack(anchor=tk.W, padx=10, pady=(2, 2))

        self.log_box = tk.Text(
            parent,
            height=6,
            bg="#FAFBFC",
            fg=TEXT_MAIN,
            font=("Consolas", 8),
            relief=tk.FLAT,
            highlightbackground=BORDER_COLOR,
            highlightthickness=1,
            state=tk.DISABLED,
        )
        self.log_box.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 8))

    def _build_tune_tab(self, parent: tk.Frame) -> None:
        tk.Label(
            parent, text="PER-MOTOR SPEED TRIM (us)", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 8, "bold")
        ).pack(anchor=tk.W, padx=10, pady=(8, 4))

        m_box = tk.Frame(parent, bg="#F8FAFC", highlightbackground=BORDER_COLOR, highlightthickness=1)
        m_box.pack(fill=tk.X, padx=10, pady=(0, 8))
        for idx, lbl in enumerate(("M1 (FR) Trim", "M2 (RR) Trim", "M3 (RL) Trim", "M4 (FL) Trim")):
            row = tk.Frame(m_box, bg="#F8FAFC")
            row.pack(fill=tk.X, padx=8, pady=2)
            tk.Label(row, text=lbl, bg="#F8FAFC", fg=TEXT_MAIN, font=("Segoe UI", 9), width=14, anchor=tk.W).pack(side=tk.LEFT)
            ttk.Spinbox(row, from_=-60, to=60, increment=2, textvariable=self.trim_m[idx], width=8).pack(side=tk.RIGHT)

        tk.Label(
            parent, text="LEVEL OFFSET & CAGE SAFETY CAP", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 8, "bold")
        ).pack(anchor=tk.W, padx=10, pady=(4, 4))

        l_box = tk.Frame(parent, bg="#F8FAFC", highlightbackground=BORDER_COLOR, highlightthickness=1)
        l_box.pack(fill=tk.X, padx=10, pady=(0, 8))
        for text, var, lo, hi, inc in (
            ("Level Roll (deg)", self.lvl_roll, -10.0, 10.0, 0.1),
            ("Level Pitch (deg)", self.lvl_pitch, -10.0, 10.0, 0.1),
            ("Max ESC Cap (us)", self.esc_cap_us, 1200, 1850, 50),
            ("Yaw Sign (-1 / +1)", self.yaw_sign, -1, 1, 2),
        ):
            row = tk.Frame(l_box, bg="#F8FAFC")
            row.pack(fill=tk.X, padx=8, pady=2)
            tk.Label(row, text=text, bg="#F8FAFC", fg=TEXT_MAIN, font=("Segoe UI", 9), width=17, anchor=tk.W).pack(side=tk.LEFT)
            ttk.Spinbox(row, from_=lo, to=hi, increment=inc, textvariable=var, width=8).pack(side=tk.RIGHT)

        ttk.Button(l_box, text="Capture Flat Level Here", command=self._capture_level_here).pack(fill=tk.X, padx=8, pady=(4, 6))

        tk.Label(
            parent, text="DUAL-LOOP PID GAINS", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 8, "bold")
        ).pack(anchor=tk.W, padx=10, pady=(4, 4))

        p_box = tk.Frame(parent, bg="#F8FAFC", highlightbackground=BORDER_COLOR, highlightthickness=1)
        p_box.pack(fill=tk.X, padx=10, pady=(0, 8))
        for text, var, lo, hi, inc in (
            ("Rate R/P  Kp", self.rate_p, 0.0, 3.0, 0.025),
            ("Rate R/P  Ki", self.rate_i, 0.0, 10.0, 0.1),
            ("Rate R/P  Kd", self.rate_d, 0.0, 0.05, 0.001),
            ("Angle R/P Kp", self.angle_p, 0.0, 8.0, 0.1),
            ("Angle R/P Ki", self.angle_i, 0.0, 3.0, 0.05),
            ("Yaw Rate  Kp", self.yaw_p, 0.0, 10.0, 0.2),
            ("Yaw Rate  Ki", self.yaw_i, 0.0, 10.0, 0.2),
        ):
            row = tk.Frame(p_box, bg="#F8FAFC")
            row.pack(fill=tk.X, padx=8, pady=2)
            tk.Label(row, text=text, bg="#F8FAFC", fg=TEXT_MAIN, font=("Segoe UI", 9), width=15, anchor=tk.W).pack(side=tk.LEFT)
            ttk.Spinbox(row, from_=lo, to=hi, increment=inc, textvariable=var, width=8).pack(side=tk.RIGHT)

        tk.Button(
            parent,
            text="APPLY TRIM & PID TO ESP32",
            bg=TRACE_ROLL,
            fg="#FFFFFF",
            font=("Segoe UI", 9, "bold"),
            relief=tk.FLAT,
            pady=6,
            cursor="hand2",
            command=self._send_tuning_to_esp32,
        ).pack(fill=tk.X, padx=10, pady=(4, 8))

    def _bind_keys(self) -> None:
        self.root.bind("<space>", lambda _e: self._emergency_kill())
        self.root.bind("<Escape>", lambda _e: self._emergency_kill())
        self.root.bind("<KeyPress-w>", lambda _e: self._step_thr(2))
        self.root.bind("<KeyPress-s>", lambda _e: self._step_thr(-2))
        self.root.bind("<KeyPress-Up>", lambda _e: self.pitch_cmd.set(40))
        self.root.bind("<KeyRelease-Up>", lambda _e: self.pitch_cmd.set(0))
        self.root.bind("<KeyPress-Down>", lambda _e: self.pitch_cmd.set(-40))
        self.root.bind("<KeyRelease-Down>", lambda _e: self.pitch_cmd.set(0))
        self.root.bind("<KeyPress-Left>", lambda _e: self.roll_cmd.set(-40))
        self.root.bind("<KeyRelease-Left>", lambda _e: self.roll_cmd.set(0))
        self.root.bind("<KeyPress-Right>", lambda _e: self.roll_cmd.set(40))
        self.root.bind("<KeyRelease-Right>", lambda _e: self.roll_cmd.set(0))
        self.root.bind("<KeyPress-a>", lambda _e: self.yaw_cmd.set(-40))
        self.root.bind("<KeyRelease-a>", lambda _e: self.yaw_cmd.set(0))
        self.root.bind("<KeyPress-d>", lambda _e: self.yaw_cmd.set(40))
        self.root.bind("<KeyRelease-d>", lambda _e: self.yaw_cmd.set(0))

    def _reconnect_link(self) -> None:
        self._emergency_kill()
        sel = self.transport_var.get()
        if sel.startswith("USB"):
            port = sel.split("(")[1].rstrip(")")
            self.link.start_usb(port, 115200)
        else:
            self.link.start_udp("192.168.4.1", 4210)

    def _append_log(self, msg: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        self.log_box.configure(state=tk.NORMAL)
        self.log_box.insert(tk.END, f"[{ts}] {msg}\n")
        self.log_box.see(tk.END)
        if int(self.log_box.index("end-1c").split(".")[0]) > 150:
            self.log_box.delete("1.0", "30.0")
        self.log_box.configure(state=tk.DISABLED)

    def _toggle_arm(self) -> None:
        if not self.req_armed:
            if self.thr_pct.get() > 0.5:
                self._append_log("BLOCKED: Lower throttle to 0% before arming!")
                return
            self._send_tuning_to_esp32()
            self.req_armed = True
            self.scl_thr.configure(state=tk.NORMAL)
            self.btn_arm.configure(text="DISARM MOTORS (LOCK)", bg=COLOR_ARMED)
            self._append_log(f"ARM requested ({self.motor_target.get()})...")
        else:
            self._set_disarmed("Manual DISARM")

    def _set_disarmed(self, reason: str) -> None:
        self.req_armed = False
        self.thr_pct.set(0.0)
        self.scl_thr.configure(state=tk.DISABLED)
        self.btn_arm.configure(text="ENABLE ARM (UNLOCK MOTORS)", bg="#334155")
        self._append_log(reason)

    def _emergency_kill(self) -> None:
        self._set_disarmed("EMERGENCY STOP TRIGGERED (1000 us)")
        for _ in range(3):
            self.link.send_line("KILL")

    def _step_thr(self, delta: float) -> None:
        if not self.req_armed:
            return
        self.thr_pct.set(max(0.0, min(100.0, self.thr_pct.get() + delta)))

    def _set_thr(self, val: float) -> None:
        if not self.req_armed:
            self.thr_pct.set(0.0)
            return
        self.thr_pct.set(max(0.0, min(100.0, val)))

    def _zero_yaw(self) -> None:
        self.yaw_est = 0.0

    def _capture_level_here(self) -> None:
        self.lvl_roll.set(round(self.lvl_roll.get() + self.roll, 2))
        self.lvl_pitch.set(round(self.lvl_pitch.get() + self.pitch, 2))
        self._send_tuning_to_esp32()
        self._append_log(f"Captured flat level: Roll={self.lvl_roll.get():.2f}, Pitch={self.lvl_pitch.get():.2f}")

    def _send_tuning_to_esp32(self) -> None:
        y_sign = 1 if self.yaw_sign.get() >= 0 else -1
        trim_cmd = (
            f"TRIM,{self.trim_m[0].get():.1f},{self.trim_m[1].get():.1f},"
            f"{self.trim_m[2].get():.1f},{self.trim_m[3].get():.1f},"
            f"{self.lvl_roll.get():.2f},{self.lvl_pitch.get():.2f},"
            f"{int(self.esc_cap_us.get())},{y_sign}"
        )
        pid_cmd = (
            f"PID,{self.rate_p.get():.4f},{self.rate_i.get():.4f},{self.rate_d.get():.5f},"
            f"{self.angle_p.get():.3f},{self.angle_i.get():.3f},{self.yaw_p.get():.3f},{self.yaw_i.get():.3f}"
        )
        self.link.send_line(trim_cmd)
        self.link.send_line(pid_cmd)

    def _current_mode_id(self) -> int:
        mapping = {"ALL 4": 0, "M1 FR": 1, "M2 RR": 2, "M3 RL": 3, "M4 FL": 4, "Flight PID": 5}
        return mapping.get(self.motor_target.get(), 5)

    def _active_max_us(self) -> int:
        return int(self.esc_cap_us.get()) if self._current_mode_id() == 5 else BENCH_MAX_US

    def _send_control_heartbeat(self) -> None:
        pct = self.thr_pct.get() if self.req_armed else 0.0
        max_us = self._active_max_us()
        thr_us = int(round(ESC_MIN_US + (pct / 100.0) * (max_us - ESC_MIN_US)))
        cmd = (
            f"CMD,{1 if self.req_armed else 0},{self._current_mode_id()},"
            f"{thr_us},{int(self.roll_cmd.get())},{int(self.pitch_cmd.get())},{int(self.yaw_cmd.get())}"
        )
        self.link.send_line(cmd)

    def _drain_queue(self) -> None:
        while not self.rx_queue.empty():
            kind, payload = self.rx_queue.get_nowait()
            if kind == "log":
                self._append_log(payload)
                continue

            parsed = parse_tlm_packet(payload)
            if parsed is None:
                self._append_log(payload)
                continue

            now = time.monotonic()
            dt = min(now - self.last_rx_time, 0.2) if self.last_rx_time else 0.04
            self.last_rx_time = now
            self.rx_timestamps.append(now)

            self.esp_armed = int(parsed["arm"])
            self.roll = parsed["roll"]
            self.pitch = parsed["pitch"]
            self.rate_yaw = parsed["rate_yaw"]
            self.motors_us = [int(parsed["m1"]), int(parsed["m2"]), int(parsed["m3"]), int(parsed["m4"])]

            if abs(self.rate_yaw) > YAW_DEADBAND_DPS:
                self.yaw_est = (self.yaw_est + self.rate_yaw * dt + 180.0) % 360.0 - 180.0

            self.roll_hist.append(self.roll)
            self.pitch_hist.append(self.pitch)
            for i in range(4):
                self.m_hist[i].append(self.motors_us[i])

    def _draw_3d_sim(self) -> None:
        cv = self.sim_canvas
        cv.delete("all")
        cx, cy, scale = 195.0, 152.0, 114.0
        floor_z = -0.45

        for g in (-0.8, -0.4, 0.0, 0.4, 0.8):
            p1 = project_iso(-0.8, g, floor_z, cx, cy, scale)
            p2 = project_iso(0.8, g, floor_z, cx, cy, scale)
            cv.create_line(p1[0], p1[1], p2[0], p2[1], fill="#E2E8F0")
            p3 = project_iso(g, -0.8, floor_z, cx, cy, scale)
            p4 = project_iso(g, 0.8, floor_z, cx, cy, scale)
            cv.create_line(p3[0], p3[1], p4[0], p4[1], fill="#E2E8F0")

        arm = 0.66
        motors_local = [
            ("M1", arm, -arm, 0.0, "#B91C1C", 0),
            ("M2", -arm, -arm, 0.0, "#475569", 1),
            ("M3", -arm, arm, 0.0, "#475569", 2),
            ("M4", arm, arm, 0.0, "#B91C1C", 3),
        ]

        origin_3d = rotate_point_3d(0.0, 0.0, 0.0, self.roll, self.pitch, self.yaw_est)
        nose_3d = rotate_point_3d(0.78, 0.0, 0.0, self.roll, self.pitch, self.yaw_est)
        rot_motors = [
            (lbl, mx, my, mz, *rotate_point_3d(mx, my, mz, self.roll, self.pitch, self.yaw_est), col, idx)
            for lbl, mx, my, mz, col, idx in motors_local
        ]

        sh_orig = project_iso(origin_3d[0], origin_3d[1], floor_z, cx, cy, scale)
        for _, _, _, _, wx, wy, _, _, _ in rot_motors:
            sh_m = project_iso(wx, wy, floor_z, cx, cy, scale)
            cv.create_line(sh_orig[0], sh_orig[1], sh_m[0], sh_m[1], fill="#CBD5E1", width=2)

        p_orig = project_iso(*origin_3d, cx, cy, scale)
        p_nose = project_iso(*nose_3d, cx, cy, scale)

        items = []
        for lbl, mx, my, mz, wx, wy, wz, col, idx in rot_motors:
            pm = project_iso(wx, wy, wz, cx, cy, scale)
            items.append((pm[2], lbl, mx, my, mz, pm, col, idx))
        items.sort(key=lambda it: it[0])

        def draw_arm_and_rotor(lbl, mx, my, mz, pm, col, idx):
            us = self.motors_us[idx]
            active = us > 1015
            ring_col = "#0284C7" if active else col
            cv.create_line(p_orig[0], p_orig[1], pm[0], pm[1], fill=col, width=3)

            ring_r = 0.25
            pts: list[float] = []
            for i in range(16):
                a = 2 * math.pi * i / 16
                wx, wy, wz = rotate_point_3d(
                    mx + ring_r * math.cos(a), my + ring_r * math.sin(a), mz, self.roll, self.pitch, self.yaw_est
                )
                sx, sy, _ = project_iso(wx, wy, wz, cx, cy, scale)
                pts.extend((sx, sy))
            cv.create_polygon(pts, fill="", outline=ring_col, width=2 if active else 1.2)

            if active:
                self.rotor_phase[idx] += (us - 1000) * 0.002
                ba = self.rotor_phase[idx]
                bx1, by1, bz1 = rotate_point_3d(
                    mx + ring_r * math.cos(ba), my + ring_r * math.sin(ba), mz, self.roll, self.pitch, self.yaw_est
                )
                bx2, by2, bz2 = rotate_point_3d(
                    mx - ring_r * math.cos(ba), my - ring_r * math.sin(ba), mz, self.roll, self.pitch, self.yaw_est
                )
                s1 = project_iso(bx1, by1, bz1, cx, cy, scale)
                s2 = project_iso(bx2, by2, bz2, cx, cy, scale)
                cv.create_line(s1[0], s1[1], s2[0], s2[1], fill="#0284C7", width=2)

            cv.create_oval(pm[0] - 3, pm[1] - 3, pm[0] + 3, pm[1] + 3, fill=col, outline="")
            cv.create_text(pm[0], pm[1] - 16, text=f"{lbl} ({us})", fill=TEXT_MAIN if active else TEXT_MUTED, font=("Consolas", 8, "bold"))

        for depth, lbl, mx, my, mz, pm, col, idx in items:
            if depth <= p_orig[2]:
                draw_arm_and_rotor(lbl, mx, my, mz, pm, col, idx)

        plate_pts: list[float] = []
        for px_l, py_l in ((0.18, -0.14), (-0.18, -0.14), (-0.18, 0.14), (0.18, 0.14)):
            wx, wy, wz = rotate_point_3d(px_l, py_l, 0.0, self.roll, self.pitch, self.yaw_est)
            sx, sy, _ = project_iso(wx, wy, wz, cx, cy, scale)
            plate_pts.extend((sx, sy))
        cv.create_polygon(plate_pts, fill="#334155", outline="#0F172A", width=1.5)
        cv.create_line(p_orig[0], p_orig[1], p_nose[0], p_nose[1], fill=TRACE_ROLL, width=2.5, arrow=tk.LAST)

        for depth, lbl, mx, my, mz, pm, col, idx in items:
            if depth > p_orig[2]:
                draw_arm_and_rotor(lbl, mx, my, mz, pm, col, idx)

    def _draw_motor_bars(self) -> None:
        cv = self.motor_bars_canvas
        cv.delete("all")
        names = ("M1 (FR)", "M2 (RR)", "M3 (RL)", "M4 (FL)")
        bar_w = 54
        gap = 34
        start_x = 34
        top_y, bot_y = 22, 136
        bar_h = bot_y - top_y
        span = max(350, self._active_max_us() - 1000)

        for i in range(4):
            x0 = start_x + i * (bar_w + gap)
            x1 = x0 + bar_w
            us = self.motors_us[i]
            frac = max(0.0, min(1.0, (us - 1000) / span))
            fill_y = bot_y - frac * bar_h

            cv.create_rectangle(x0, top_y, x1, bot_y, fill="#FFFFFF", outline=BORDER_COLOR)
            if frac > 0:
                col = "#0284C7" if us <= 1450 else "#D97706"
                cv.create_rectangle(x0 + 1, fill_y, x1 - 1, bot_y - 1, fill=col, outline="")

            cv.create_text((x0 + x1) / 2, top_y - 10, text=f"{us} us", fill=TEXT_MAIN, font=("Consolas", 8, "bold"))
            cv.create_text((x0 + x1) / 2, bot_y + 14, text=names[i], fill=TEXT_MUTED, font=("Segoe UI", 8, "bold"))

    def _draw_scope(self, cv: tk.Canvas, title: str, series: list[tuple[str, list[float], str]], y_min: float, y_max: float, unit: str) -> None:
        cv.delete("all")
        w, h = cv.winfo_width(), cv.winfo_height()
        if w < 140 or h < 90:
            return

        pad_l, pad_r, pad_t, pad_b = 54, 14, 24, 14
        pw, ph = w - pad_l - pad_r, h - pad_t - pad_b

        cv.create_text(pad_l, 11, anchor=tk.W, text=title, fill=TEXT_MUTED, font=("Segoe UI", 8, "bold"))
        lx = w - pad_r
        for name, vals, color in reversed(series):
            v = vals[-1] if vals else 0.0
            txt = f"{name}: {v:.1f} {unit}"
            cv.create_text(lx, 11, anchor=tk.E, text=txt, fill=color, font=("Consolas", 8, "bold"))
            lx -= len(txt) * 7 + 12

        def map_y(val: float) -> float:
            ratio = max(0.0, min(1.0, (val - y_min) / (y_max - y_min)))
            return pad_t + ph * (1.0 - ratio)

        cv.create_rectangle(pad_l, pad_t, pad_l + pw, pad_t + ph, outline=BORDER_COLOR, fill="#FFFFFF")
        for i in range(5):
            frac = i / 4.0
            yy = pad_t + ph * frac
            val_tick = y_max - frac * (y_max - y_min)
            cv.create_line(pad_l, yy, pad_l + pw, yy, fill=GRID_MAJOR, dash=(2, 3))
            cv.create_text(pad_l - 6, yy, text=f"{val_tick:.0f}", anchor=tk.E, fill=TEXT_MUTED, font=("Consolas", 8))

        if y_min < 0 < y_max:
            y0 = map_y(0.0)
            cv.create_line(pad_l, y0, pad_l + pw, y0, fill=GRID_ZERO, width=1, dash=(4, 4))

        for _, vals, color in series:
            n = len(vals)
            if n < 2:
                continue
            coords: list[float] = []
            x_step = pw / (MAX_SAMPLES - 1)
            x_offset = pad_l + pw - (n - 1) * x_step
            for idx, val in enumerate(vals):
                coords.append(x_offset + idx * x_step)
                coords.append(map_y(val))
            cv.create_line(coords, fill=color, width=1.6)

    def _tick(self) -> None:
        self._drain_queue()
        now = time.monotonic()

        if now - self.last_tx_time >= 0.03:
            self.last_tx_time = now
            self._send_control_heartbeat()

        age = now - self.last_rx_time if self.last_rx_time else 999.0
        if age < SIGNAL_TIMEOUT_SEC:
            self.lbl_link.configure(text="LINK: ONLINE", fg=COLOR_ARMED)
        else:
            self.lbl_link.configure(text="LINK: NO TELEMETRY", fg=COLOR_KILL)

        if len(self.rx_timestamps) >= 2:
            span = self.rx_timestamps[-1] - self.rx_timestamps[0]
            hz = (len(self.rx_timestamps) - 1) / span if span > 0 else 0.0
        else:
            hz = 0.0
        self.lbl_hz.configure(text=f"{hz:4.1f} Hz")

        pct = self.thr_pct.get() if self.req_armed else 0.0
        max_us = self._active_max_us()
        req_us = int(round(ESC_MIN_US + (pct / 100.0) * (max_us - ESC_MIN_US)))
        self.lbl_thr_readout.configure(text=f"{pct:.0f} %  ({req_us} us)")
        self.lbl_stick.configure(
            text=f"Roll: {int(self.roll_cmd.get()):+d}  |  Pitch: {int(self.pitch_cmd.get()):+d}  |  Yaw: {int(self.yaw_cmd.get()):+d}"
        )

        if self.esp_armed == 1:
            self.lbl_arm_state.configure(text=f"STATE: ARMED ({self.motor_target.get()})", fg=COLOR_ARMED)
        elif self.req_armed:
            self.lbl_arm_state.configure(text="STATE: WAITING ESP32 ARM...", fg="#B45309")
        else:
            self.lbl_arm_state.configure(text="STATE: DISARMED (MOTORS LOCKED)", fg=COLOR_KILL)

        self.lbl_att_nums.configure(
            text=f"Roll: {self.roll:+.2f}°   Pitch: {self.pitch:+.2f}°   YawRate: {self.rate_yaw:+.2f}°/s"
        )

        self._draw_3d_sim()
        self._draw_motor_bars()

        self._draw_scope(
            self.plot_ang_canvas,
            "IMU ATTITUDE [deg]",
            [("Roll", list(self.roll_hist), TRACE_ROLL), ("Pitch", list(self.pitch_hist), TRACE_PITCH)],
            -45.0,
            45.0,
            "°",
        )
        self._draw_scope(
            self.plot_esc_canvas,
            "ESC MOTOR COMMANDS [us]",
            [
                ("M1", [float(v) for v in self.m_hist[0]], TRACE_ROLL),
                ("M2", [float(v) for v in self.m_hist[1]], TRACE_PITCH),
                ("M3", [float(v) for v in self.m_hist[2]], TRACE_YAW),
                ("M4", [float(v) for v in self.m_hist[3]], "#D97706"),
            ],
            980.0,
            float(max_us + 40),
            "us",
        )

        self.root.after(16, self._tick)

    def _on_close(self) -> None:
        self._emergency_kill()
        self.link.stop()
        self.root.destroy()


def main() -> int:
    parser = argparse.ArgumentParser(description="UAV Ground Control Station (USB & Wi-Fi UDP)")
    parser.add_argument("--port", help="Optional COM port override (auto-detected by default).")
    parser.add_argument("--wifi", action="store_true", help="Start directly in Wi-Fi UDP mode (192.168.4.1).")
    args = parser.parse_args()

    default_port = "" if args.wifi else (args.port or find_esp32_port() or "")
    root = tk.Tk()
    FlightGcsApp(root, default_port)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
