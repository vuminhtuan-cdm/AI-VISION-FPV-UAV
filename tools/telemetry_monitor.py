"""Flight Telemetry & Attitude Monitor (Native Desktop Ground Utility).

Author: VU MINH TUAN
Project: AI-VISION-FPV-UAV

Real-time UART telemetry inspector for `tests/01_mpu6050_test`.
Features a 60 FPS 3D CAD Quad-X wireframe viewport (with rotor rings and
corner XYZ triad), avionics Artificial Horizon, timestamped UART console,
and dual synchronized oscilloscopes separating attitude [deg] from rate [deg/s].
"""

import argparse
from collections import deque
from datetime import datetime
import math
import queue
import re
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

import serial
import serial.tools.list_ports

TELEMETRY_RE = re.compile(
    r"Roll:([-+]?\d*\.?\d+),Pitch:([-+]?\d*\.?\d+),RateYaw:([-+]?\d*\.?\d+)"
)

MAX_SAMPLES = 300
YAW_DEADBAND_DPS = 0.25
SIGNAL_TIMEOUT_SEC = 1.5

# Restrained precision instrument palette
BG_APP = "#EFF2F6"
BG_PANEL = "#FFFFFF"
BORDER_COLOR = "#CBD5E1"
GRID_MAJOR = "#E2E8F0"
GRID_ZERO = "#94A3B8"
TEXT_MAIN = "#0F172A"
TEXT_MUTED = "#475569"

TRACE_ROLL = "#1D4ED8"   # Cobalt Blue
TRACE_PITCH = "#B91C1C"  # Crimson
TRACE_YAW = "#0F766E"    # Deep Teal


def find_esp32_port() -> str | None:
    """Auto-detect a connected CP210x / CH340 / USB-UART COM port."""
    ports = list(serial.tools.list_ports.comports())
    keywords = ("CP210", "SILICON LABS", "CH340", "USB-SERIAL", "UART")
    for p in ports:
        desc = f"{p.description} {p.manufacturer or ''}".upper()
        if any(k in desc for k in keywords):
            return p.device
    return ports[0].device if ports else None


def parse_telemetry_line(line: str) -> tuple[float, float, float] | None:
    """Extract (roll, pitch, rate_yaw) from a serial line if formatted."""
    match = TELEMETRY_RE.search(line)
    if not match:
        return None
    return float(match.group(1)), float(match.group(2)), float(match.group(3))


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


def split_circle_by_line(
    cx: float, cy: float, r: float, nx: float, ny: float, d: float, steps: int = 64
) -> tuple[list[float], list[float]]:
    """Split a circle polygon into upper (>= d) and lower (<= d) regions."""
    sky_pts: list[float] = []
    gnd_pts: list[float] = []

    def signed_dist(px: float, py: float) -> float:
        return (px - cx) * nx + (py - cy) * ny - d

    circle_pts = [
        (cx + r * math.cos(2 * math.pi * i / steps), cy + r * math.sin(2 * math.pi * i / steps))
        for i in range(steps)
    ]

    for i in range(steps):
        p1 = circle_pts[i]
        p2 = circle_pts[(i + 1) % steps]
        d1 = signed_dist(*p1)
        d2 = signed_dist(*p2)

        if d1 >= 0:
            sky_pts.extend(p1)
        if d1 <= 0:
            gnd_pts.extend(p1)

        if (d1 > 0 and d2 < 0) or (d1 < 0 and d2 > 0):
            t = d1 / (d1 - d2)
            ix = p1[0] + t * (p2[0] - p1[0])
            iy = p1[1] + t * (p2[1] - p1[1])
            sky_pts.extend((ix, iy))
            gnd_pts.extend((ix, iy))

    return sky_pts, gnd_pts


class SerialReaderThread(threading.Thread):
    """Non-blocking background UART reader with automatic port recovery."""

    def __init__(self, port: str, baud: int, out_queue: queue.Queue) -> None:
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.out_queue = out_queue
        self.stop_event = threading.Event()

    def run(self) -> None:
        ser: serial.Serial | None = None
        buf = ""
        while not self.stop_event.is_set():
            if ser is None:
                try:
                    ser = serial.Serial(self.port, self.baud, timeout=0.05)
                    buf = ""
                    self.out_queue.put(("status", f"Port {self.port} opened ({self.baud} 8N1)"))
                except serial.SerialException as exc:
                    self.out_queue.put(("error", f"Waiting for {self.port}: {exc}"))
                    time.sleep(1.2)
                    continue

            try:
                waiting = ser.in_waiting
                data = ser.read(waiting if waiting > 0 else 1)
                if not data:
                    continue
                buf += data.decode("utf-8", errors="ignore")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    line = line.strip()
                    if line:
                        self.out_queue.put(("line", line))
            except (serial.SerialException, OSError) as exc:
                self.out_queue.put(("error", f"Port disconnected: {exc}"))
                try:
                    ser.close()
                except Exception:
                    pass
                ser = None
                time.sleep(1.0)

        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass


class TelemetryMonitorApp:
    """Native-style engineering telemetry monitor and attitude inspector."""

    def __init__(self, root: tk.Tk, port: str, baud: int) -> None:
        self.root = root
        self.port = port
        self.baud = baud
        self.rx_queue: queue.Queue = queue.Queue()

        self.roll = 0.0
        self.pitch = 0.0
        self.rate_yaw = 0.0
        self.yaw_est = 0.0
        self.packet_count = 0
        self.last_rx_time = 0.0
        self.rx_timestamps: deque[float] = deque(maxlen=40)
        self.paused = False

        self.roll_hist: deque[float] = deque(maxlen=MAX_SAMPLES)
        self.pitch_hist: deque[float] = deque(maxlen=MAX_SAMPLES)
        self.yaw_hist: deque[float] = deque(maxlen=MAX_SAMPLES)

        self.show_roll = tk.BooleanVar(value=True)
        self.show_pitch = tk.BooleanVar(value=True)
        self.show_yaw = tk.BooleanVar(value=True)
        self.angle_scale = tk.StringVar(value="Auto")
        self.rate_scale = tk.StringVar(value="Auto")
        self.view_mode = tk.StringVar(value="3D CAD")

        self._apply_native_theme()
        self._build_ui()
        self.reader = SerialReaderThread(port, baud, self.rx_queue)
        self.reader.start()

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._tick()

    def _apply_native_theme(self) -> None:
        style = ttk.Style()
        for theme in ("vista", "clam", "default"):
            if theme in style.theme_names():
                style.theme_use(theme)
                break

    def _build_ui(self) -> None:
        self.root.title(f"UAV Telemetry Inspector [{self.port} @ {self.baud}] — Author: VU MINH TUAN")
        self.root.geometry("1260x720")
        self.root.minsize(1080, 580)
        self.root.configure(bg=BG_APP)

        # Top Instrument Toolbar
        toolbar = tk.Frame(self.root, bg=BG_PANEL, height=40, highlightbackground=BORDER_COLOR, highlightthickness=1)
        toolbar.pack(side=tk.TOP, fill=tk.X, padx=8, pady=(8, 6))
        toolbar.pack_propagate(False)

        tk.Label(
            toolbar, text="Author: VU MINH TUAN", bg=BG_PANEL, fg=TEXT_MAIN, font=("Segoe UI", 9, "bold")
        ).pack(side=tk.LEFT, padx=(10, 10))

        tk.Frame(toolbar, bg=BORDER_COLOR, width=1, height=22).pack(side=tk.LEFT, padx=2)

        self.lbl_status = tk.Label(
            toolbar, text=f"LINK: CONNECTING ({self.port})", bg=BG_PANEL, fg="#B45309", font=("Segoe UI", 9, "bold")
        )
        self.lbl_status.pack(side=tk.LEFT, padx=(10, 10))

        tk.Frame(toolbar, bg=BORDER_COLOR, width=1, height=22).pack(side=tk.LEFT, padx=2)

        self.lbl_stats = tk.Label(
            toolbar, text="0.0 Hz  |  0 pkts", bg=BG_PANEL, fg=TEXT_MUTED, font=("Consolas", 9)
        )
        self.lbl_stats.pack(side=tk.LEFT, padx=10)

        tk.Frame(toolbar, bg=BORDER_COLOR, width=1, height=22).pack(side=tk.LEFT, padx=2)

        ttk.Checkbutton(toolbar, text="Roll", variable=self.show_roll).pack(side=tk.LEFT, padx=(10, 4))
        ttk.Checkbutton(toolbar, text="Pitch", variable=self.show_pitch).pack(side=tk.LEFT, padx=4)
        ttk.Checkbutton(toolbar, text="YawRate", variable=self.show_yaw).pack(side=tk.LEFT, padx=4)

        ttk.Button(toolbar, text="Zero Heading", command=self._reset_yaw).pack(side=tk.RIGHT, padx=(4, 10))
        ttk.Button(toolbar, text="Clear", command=self._clear_plot).pack(side=tk.RIGHT, padx=4)
        self.btn_pause = ttk.Button(toolbar, text="Pause", command=self._toggle_pause)
        self.btn_pause.pack(side=tk.RIGHT, padx=4)

        ttk.Combobox(
            toolbar, textvariable=self.rate_scale, values=["Auto", "±30", "±120", "±250"], state="readonly", width=6
        ).pack(side=tk.RIGHT, padx=(2, 8))
        tk.Label(toolbar, text="Rate:", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 9)).pack(side=tk.RIGHT)

        ttk.Combobox(
            toolbar, textvariable=self.angle_scale, values=["Auto", "±15°", "±45°", "±90°"], state="readonly", width=6
        ).pack(side=tk.RIGHT, padx=(2, 8))
        tk.Label(toolbar, text="Angle:", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 9)).pack(side=tk.RIGHT)

        # Main workspace
        main = tk.Frame(self.root, bg=BG_APP)
        main.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))

        # Left column: 3D Attitude + Telemetry Table + UART Console
        left_panel = tk.Frame(main, bg=BG_PANEL, width=360, highlightbackground=BORDER_COLOR, highlightthickness=1)
        left_panel.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 6))
        left_panel.pack_propagate(False)

        att_bar = tk.Frame(left_panel, bg=BG_PANEL)
        att_bar.pack(fill=tk.X, padx=10, pady=(8, 4))
        tk.Label(att_bar, text="ATTITUDE REFERENCE", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 8, "bold")).pack(
            side=tk.LEFT
        )
        ttk.Combobox(
            att_bar, textvariable=self.view_mode, values=["3D CAD", "Horizon"], state="readonly", width=9
        ).pack(side=tk.RIGHT)

        self.att_canvas = tk.Canvas(
            left_panel, width=338, height=250, bg="#FAFBFC", highlightbackground=BORDER_COLOR, highlightthickness=1
        )
        self.att_canvas.pack(padx=10, pady=(0, 8))

        # Structured 4-row engineering readout table
        tbl_frame = tk.Frame(left_panel, bg=BORDER_COLOR, bd=0)
        tbl_frame.pack(fill=tk.X, padx=10, pady=(0, 8))
        self.val_roll = self._add_table_row(tbl_frame, 0, "Roll Angle", "deg", TRACE_ROLL)
        self.val_pitch = self._add_table_row(tbl_frame, 1, "Pitch Angle", "deg", TRACE_PITCH)
        self.val_yaw_rate = self._add_table_row(tbl_frame, 2, "Gyro Yaw Rate", "deg/s", TRACE_YAW)
        self.val_heading = self._add_table_row(tbl_frame, 3, "Est. Heading", "deg", TEXT_MAIN)

        tk.Label(
            left_panel, text="UART CONSOLE (115200 8N1)", bg=BG_PANEL, fg=TEXT_MUTED, font=("Segoe UI", 8, "bold")
        ).pack(anchor=tk.W, padx=10, pady=(2, 2))

        self.log_box = tk.Text(
            left_panel,
            height=6,
            bg="#FAFBFC",
            fg=TEXT_MAIN,
            font=("Consolas", 8),
            relief=tk.FLAT,
            highlightbackground=BORDER_COLOR,
            highlightthickness=1,
            state=tk.DISABLED,
        )
        self.log_box.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 10))

        # Right column: Two synchronized stacked oscilloscopes
        right_panel = tk.Frame(main, bg=BG_PANEL, highlightbackground=BORDER_COLOR, highlightthickness=1)
        right_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self.plot_ang_canvas = tk.Canvas(right_panel, bg=BG_PANEL, highlightthickness=0)
        self.plot_ang_canvas.pack(fill=tk.BOTH, expand=True, padx=6, pady=(6, 2))

        tk.Frame(right_panel, bg=BORDER_COLOR, height=1).pack(fill=tk.X, padx=10)

        self.plot_rate_canvas = tk.Canvas(right_panel, bg=BG_PANEL, highlightthickness=0)
        self.plot_rate_canvas.pack(fill=tk.BOTH, expand=True, padx=6, pady=(2, 6))

    def _add_table_row(self, parent: tk.Frame, row_idx: int, label: str, unit: str, color: str) -> tk.Label:
        bg = "#FAFBFC" if row_idx % 2 == 0 else "#FFFFFF"
        row = tk.Frame(parent, bg=bg)
        row.pack(fill=tk.X, padx=1, pady=(1 if row_idx == 0 else 0, 1))
        tk.Label(row, text=label, bg=bg, fg=TEXT_MUTED, font=("Segoe UI", 9), width=15, anchor=tk.W).pack(
            side=tk.LEFT, padx=(8, 4), pady=4
        )
        tk.Label(row, text=unit, bg=bg, fg=TEXT_MUTED, font=("Consolas", 8), width=6, anchor=tk.E).pack(
            side=tk.RIGHT, padx=(0, 8)
        )
        val_lbl = tk.Label(row, text="+0.00", bg=bg, fg=color, font=("Consolas", 10, "bold"), anchor=tk.E)
        val_lbl.pack(side=tk.RIGHT, padx=4)
        return val_lbl

    def _append_log(self, msg: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        self.log_box.configure(state=tk.NORMAL)
        self.log_box.insert(tk.END, f"[{ts}] {msg}\n")
        self.log_box.see(tk.END)
        if int(self.log_box.index("end-1c").split(".")[0]) > 150:
            self.log_box.delete("1.0", "30.0")
        self.log_box.configure(state=tk.DISABLED)

    def _reset_yaw(self) -> None:
        self.yaw_est = 0.0

    def _clear_plot(self) -> None:
        self.roll_hist.clear()
        self.pitch_hist.clear()
        self.yaw_hist.clear()
        self.packet_count = 0

    def _toggle_pause(self) -> None:
        self.paused = not self.paused
        self.btn_pause.configure(text="Resume" if self.paused else "Pause")

    def _drain_queue(self) -> None:
        while not self.rx_queue.empty():
            kind, payload = self.rx_queue.get_nowait()
            if kind in ("status", "error"):
                self._append_log(payload)
                continue

            parsed = parse_telemetry_line(payload)
            if parsed is None:
                self._append_log(payload)
                continue

            now = time.monotonic()
            dt = min(now - self.last_rx_time, 0.2) if self.last_rx_time else 0.05
            self.last_rx_time = now
            self.rx_timestamps.append(now)
            self.packet_count += 1

            if self.paused:
                continue

            self.roll, self.pitch, self.rate_yaw = parsed
            if abs(self.rate_yaw) > YAW_DEADBAND_DPS:
                self.yaw_est = (self.yaw_est + self.rate_yaw * dt + 180.0) % 360.0 - 180.0

            self.roll_hist.append(self.roll)
            self.pitch_hist.append(self.pitch)
            self.yaw_hist.append(self.rate_yaw)

    def _draw_rotor_ring(self, cv: tk.Canvas, mx: float, my: float, mz: float, cx: float, cy: float, scale: float, color: str) -> None:
        ring_r = 0.24
        pts: list[float] = []
        for i in range(16):
            a = 2 * math.pi * i / 16
            wx, wy, wz = rotate_point_3d(
                mx + ring_r * math.cos(a), my + ring_r * math.sin(a), mz, self.roll, self.pitch, self.yaw_est
            )
            sx, sy, _ = project_iso(wx, wy, wz, cx, cy, scale)
            pts.extend((sx, sy))
        cv.create_polygon(pts, fill="", outline=color, width=1.5)

    def _draw_3d_cad(self) -> None:
        """Crisp 60 FPS technical 3D CAD Quad-X wireframe with rotor rings & XYZ triad."""
        cv = self.att_canvas
        cv.delete("all")
        cx, cy, scale = 172.0, 124.0, 102.0
        floor_z = -0.45

        # Subtle reference floor plane
        for g in (-0.8, -0.4, 0.0, 0.4, 0.8):
            p1 = project_iso(-0.8, g, floor_z, cx, cy, scale)
            p2 = project_iso(0.8, g, floor_z, cx, cy, scale)
            cv.create_line(p1[0], p1[1], p2[0], p2[1], fill="#E2E8F0", width=1)
            p3 = project_iso(g, -0.8, floor_z, cx, cy, scale)
            p4 = project_iso(g, 0.8, floor_z, cx, cy, scale)
            cv.create_line(p3[0], p3[1], p4[0], p4[1], fill="#E2E8F0", width=1)

        arm = 0.66
        motors_local = [
            ("M1", arm, -arm, 0.0, "#B91C1C"),   # Front-Right
            ("M2", -arm, -arm, 0.0, "#475569"),  # Rear-Right
            ("M3", -arm, arm, 0.0, "#475569"),   # Rear-Left
            ("M4", arm, arm, 0.0, "#B91C1C"),    # Front-Left
        ]

        origin_3d = rotate_point_3d(0.0, 0.0, 0.0, self.roll, self.pitch, self.yaw_est)
        nose_3d = rotate_point_3d(0.75, 0.0, 0.0, self.roll, self.pitch, self.yaw_est)
        rot_motors = [
            (lbl, mx, my, mz, *rotate_point_3d(mx, my, mz, self.roll, self.pitch, self.yaw_est), col)
            for lbl, mx, my, mz, col in motors_local
        ]

        # Ground projection shadow
        sh_orig = project_iso(origin_3d[0], origin_3d[1], floor_z, cx, cy, scale)
        for _, _, _, _, wx, wy, _, _ in rot_motors:
            sh_m = project_iso(wx, wy, floor_z, cx, cy, scale)
            cv.create_line(sh_orig[0], sh_orig[1], sh_m[0], sh_m[1], fill="#CBD5E1", width=2)

        p_orig = project_iso(*origin_3d, cx, cy, scale)
        p_nose = project_iso(*nose_3d, cx, cy, scale)

        # Depth-sort arms
        items = []
        for lbl, mx, my, mz, wx, wy, wz, col in rot_motors:
            pm = project_iso(wx, wy, wz, cx, cy, scale)
            items.append((pm[2], lbl, mx, my, mz, pm, col))
        items.sort(key=lambda it: it[0])

        for depth, lbl, mx, my, mz, pm, col in items:
            if depth <= p_orig[2]:
                cv.create_line(p_orig[0], p_orig[1], pm[0], pm[1], fill=col, width=3)
                self._draw_rotor_ring(cv, mx, my, mz, cx, cy, scale, col)
                cv.create_oval(pm[0] - 3, pm[1] - 3, pm[0] + 3, pm[1] + 3, fill=col, outline="")
                cv.create_text(pm[0], pm[1] - 15, text=lbl, fill=TEXT_MUTED, font=("Consolas", 8, "bold"))

        # Center hub plate + forward heading vector
        plate_pts: list[float] = []
        for px_l, py_l in ((0.18, -0.14), (-0.18, -0.14), (-0.18, 0.14), (0.18, 0.14)):
            wx, wy, wz = rotate_point_3d(px_l, py_l, 0.0, self.roll, self.pitch, self.yaw_est)
            sx, sy, _ = project_iso(wx, wy, wz, cx, cy, scale)
            plate_pts.extend((sx, sy))
        cv.create_polygon(plate_pts, fill="#334155", outline="#0F172A", width=1.5)
        cv.create_line(p_orig[0], p_orig[1], p_nose[0], p_nose[1], fill=TRACE_ROLL, width=2, arrow=tk.LAST)

        for depth, lbl, mx, my, mz, pm, col in items:
            if depth > p_orig[2]:
                cv.create_line(p_orig[0], p_orig[1], pm[0], pm[1], fill=col, width=3)
                self._draw_rotor_ring(cv, mx, my, mz, cx, cy, scale, col)
                cv.create_oval(pm[0] - 3, pm[1] - 3, pm[0] + 3, pm[1] + 3, fill=col, outline="")
                cv.create_text(pm[0], pm[1] - 15, text=lbl, fill=TEXT_MUTED, font=("Consolas", 8, "bold"))

        # Corner XYZ coordinate triad
        tx0, ty0 = 36.0, 214.0
        for axis_name, ax, ay, az, acol in (
            ("X", 0.24, 0.0, 0.0, TRACE_PITCH),
            ("Y", 0.0, 0.24, 0.0, TRACE_YAW),
            ("Z", 0.0, 0.0, 0.24, TRACE_ROLL),
        ):
            wx, wy, wz = rotate_point_3d(ax, ay, az, self.roll, self.pitch, self.yaw_est)
            sx, sy, _ = project_iso(wx, wy, wz, tx0, ty0, 95.0)
            cv.create_line(tx0, ty0, sx, sy, fill=acol, width=1.5, arrow=tk.LAST)
            cv.create_text(sx, sy - 6, text=axis_name, fill=acol, font=("Consolas", 8, "bold"))

    def _draw_horizon(self) -> None:
        """Restrained avionics Artificial Horizon with Roll bank scale."""
        cv = self.att_canvas
        cv.delete("all")
        cx, cy, r = 169, 130, 102

        roll_rad = math.radians(self.roll)
        nx = math.sin(roll_rad)
        ny = -math.cos(roll_rad)
        pitch_offset = max(-r * 0.85, min(r * 0.85, self.pitch * 2.4))

        sky_pts, gnd_pts = split_circle_by_line(cx, cy, r, nx, ny, pitch_offset)
        if len(sky_pts) >= 6:
            cv.create_polygon(sky_pts, fill="#DBEAFE", outline="")
        if len(gnd_pts) >= 6:
            cv.create_polygon(gnd_pts, fill="#E5D3B3", outline="")

        tx, ty = -ny, nx
        for deg in (-20, -10, 0, 10, 20):
            off = pitch_offset - deg * 2.4
            if abs(off) > r * 0.88:
                continue
            half_w = r * 0.92 if deg == 0 else (30 if abs(deg) == 20 else 18)
            hx, hy = cx + nx * off, cy + ny * off
            cv.create_line(
                hx - tx * half_w,
                hy - ty * half_w,
                hx + tx * half_w,
                hy + ty * half_w,
                fill="#334155" if deg == 0 else "#64748B",
                width=2 if deg == 0 else 1,
            )

        for bdeg in (-45, -30, -15, 0, 15, 30, 45):
            a = math.radians(-90 + bdeg)
            x1, y1 = cx + (r - 2) * math.cos(a), cy + (r - 2) * math.sin(a)
            x2, y2 = cx + (r + 7) * math.cos(a), cy + (r + 7) * math.sin(a)
            cv.create_line(x1, y1, x2, y2, fill="#475569", width=2 if bdeg == 0 else 1)

        pa = math.radians(-90 + max(-60.0, min(60.0, self.roll)))
        px, py = cx + (r - 6) * math.cos(pa), cy + (r - 6) * math.sin(pa)
        cv.create_oval(px - 3, py - 3, px + 3, py + 3, fill=TRACE_PITCH, outline="#FFFFFF")

        cv.create_oval(cx - r, cy - r, cx + r, cy + r, outline="#475569", width=2)
        cv.create_line(cx - 38, cy, cx - 12, cy, fill=TRACE_PITCH, width=2.5)
        cv.create_line(cx + 12, cy, cx + 38, cy, fill=TRACE_PITCH, width=2.5)
        cv.create_line(cx - 12, cy, cx, cy + 7, cx + 12, cy, fill=TRACE_PITCH, width=2.5)

    def _draw_scope(
        self,
        cv: tk.Canvas,
        title: str,
        series: list[tuple[str, deque[float], str]],
        scale_str: str,
        unit: str,
    ) -> None:
        cv.delete("all")
        w = cv.winfo_width()
        h = cv.winfo_height()
        if w < 140 or h < 90:
            return

        pad_l, pad_r, pad_t, pad_b = 58, 16, 26, 18
        pw = w - pad_l - pad_r
        ph = h - pad_t - pad_b

        # Header & live values
        cv.create_text(pad_l, 12, anchor=tk.W, text=title, fill=TEXT_MUTED, font=("Segoe UI", 8, "bold"))
        lx = w - pad_r
        for name, dq, color in reversed(series):
            val = dq[-1] if dq else 0.0
            txt = f"{name}: {val:+.2f} {unit}"
            cv.create_text(lx, 12, anchor=tk.E, text=txt, fill=color, font=("Consolas", 9, "bold"))
            lx -= len(txt) * 7 + 16

        if scale_str == "Auto":
            vals = [v for _, dq, _ in series for v in dq]
            if vals:
                vmin, vmax = min(vals), max(vals)
                span = max(vmax - vmin, 0.3)
                margin = span * 0.15
                y_min, y_max = vmin - margin, vmax + margin
            else:
                y_min, y_max = -1.0, 1.0
        else:
            lim = float(scale_str.strip("±°"))
            y_min, y_max = -lim, lim

        def map_y(val: float) -> float:
            ratio = max(0.0, min(1.0, (val - y_min) / (y_max - y_min)))
            return pad_t + ph * (1.0 - ratio)

        cv.create_rectangle(pad_l, pad_t, pad_l + pw, pad_t + ph, outline=BORDER_COLOR, fill="#FFFFFF")
        for i in range(5):
            frac = i / 4.0
            yy = pad_t + ph * frac
            val_tick = y_max - frac * (y_max - y_min)
            cv.create_line(pad_l, yy, pad_l + pw, yy, fill=GRID_MAJOR, dash=(2, 3))
            cv.create_text(pad_l - 6, yy, text=f"{val_tick:.2f}", anchor=tk.E, fill=TEXT_MUTED, font=("Consolas", 8))

        if y_min < 0 < y_max:
            y0 = map_y(0.0)
            cv.create_line(pad_l, y0, pad_l + pw, y0, fill=GRID_ZERO, width=1, dash=(4, 4))

        for i in range(1, 6):
            xx = pad_l + pw * (i / 6.0)
            cv.create_line(xx, pad_t, xx, pad_t + ph, fill=GRID_MAJOR, dash=(2, 3))

        for _, dq, color in series:
            n = len(dq)
            if n < 2:
                continue
            coords: list[float] = []
            x_step = pw / (MAX_SAMPLES - 1)
            x_offset = pad_l + pw - (n - 1) * x_step
            for idx, val in enumerate(dq):
                coords.append(x_offset + idx * x_step)
                coords.append(map_y(val))
            cv.create_line(coords, fill=color, width=1.6)

    def _tick(self) -> None:
        self._drain_queue()

        now = time.monotonic()
        age = now - self.last_rx_time if self.last_rx_time else 999.0
        if age < SIGNAL_TIMEOUT_SEC:
            self.lbl_status.configure(text=f"LINK: CONNECTED ({self.port})", fg="#15803D")
        else:
            self.lbl_status.configure(text=f"LINK: NO DATA ({self.port})", fg="#B91C1C")

        if len(self.rx_timestamps) >= 2:
            span = self.rx_timestamps[-1] - self.rx_timestamps[0]
            hz = (len(self.rx_timestamps) - 1) / span if span > 0 else 0.0
        else:
            hz = 0.0
        self.lbl_stats.configure(text=f"{hz:4.1f} Hz  |  {self.packet_count} pkts")

        self.val_roll.configure(text=f"{self.roll:+.2f}")
        self.val_pitch.configure(text=f"{self.pitch:+.2f}")
        self.val_yaw_rate.configure(text=f"{self.rate_yaw:+.2f}")
        self.val_heading.configure(text=f"{self.yaw_est:+.1f}")

        if self.view_mode.get() == "3D CAD":
            self._draw_3d_cad()
        else:
            self._draw_horizon()

        ang_series = []
        if self.show_roll.get():
            ang_series.append(("Roll", self.roll_hist, TRACE_ROLL))
        if self.show_pitch.get():
            ang_series.append(("Pitch", self.pitch_hist, TRACE_PITCH))
        self._draw_scope(self.plot_ang_canvas, "ATTITUDE [deg]", ang_series, self.angle_scale.get(), "°")

        rate_series = [("YawRate", self.yaw_hist, TRACE_YAW)] if self.show_yaw.get() else []
        self._draw_scope(self.plot_rate_canvas, "GYRO ANGULAR RATE [deg/s]", rate_series, self.rate_scale.get(), "°/s")

        self.root.after(16, self._tick)

    def _on_close(self) -> None:
        self.reader.stop_event.set()
        self.root.destroy()


def main() -> int:
    parser = argparse.ArgumentParser(description="Native UAV Flight Telemetry Monitor")
    parser.add_argument("--port", help="Serial COM port (e.g., COM9). Auto-detected if omitted.")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    args = parser.parse_args()

    port = args.port or find_esp32_port()
    if not port:
        print("ERROR: No USB-UART COM port detected. Plug in the ESP32 USB cable first.")
        return 1

    root = tk.Tk()
    TelemetryMonitorApp(root, port, args.baud)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
