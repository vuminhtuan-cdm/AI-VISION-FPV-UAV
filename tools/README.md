# Telemetry & Ground Station Tools

Engineering utilities for real-time flight controller sensor inspection and debugging.

---

## `telemetry_monitor.py` — Native UAV Flight Telemetry Inspector

A lightweight 60 FPS desktop ground utility (native Windows `ttk` theme + Tkinter Canvas + background PySerial thread) designed like standard avionics/embedded tools (Betaflight Sensors / STM32CubeMonitor) to inspect telemetry from [`tests/01_mpu6050_test`](../tests/01_mpu6050_test) and [`tests/02_bmp280_test`](../tests/02_bmp280_test).

### Features
- **Dual Attitude Reference (`3D CAD` / `Horizon`):**
  - **`3D CAD` (Default):** Clean wireframe/solid Quad-X frame (`M1`–`M4`) with rotor disc rings, ground projection shadow, vertical altitude lift, and corner `XYZ` coordinate triad.
  - **`Horizon`:** Restrained avionics Artificial Horizon with pitch ladder (`±20°`) and top Roll bank-angle scale (`±45°`).
- **Triple Synchronized Oscilloscopes:**
  - **Top (`ATTITUDE [deg]`):** Dedicated `Roll` and `Pitch` traces (`Auto`, `±15°`, `±45°`, `±90°`).
  - **Middle (`GYRO ANGULAR RATE [deg/s]`):** Dedicated `YawRate` trace (`Auto`, `±30`, `±120`, `±250`).
  - **Bottom (`BAROMETRIC ALTITUDE [m]`):** Raw (`Alt_m`) vs smoothed (`SmoothAlt_m`) relative altitude (`±2 m`, `±5 m`, `Auto`).
- **Structured Readout Table & Timestamped UART Console:** Live `Hz` rate, packet counter, individual channel toggles, `Pause`, `Clear`, `Zero Heading`, and `[HH:MM:SS]` boot/I2C logs.

### Prerequisites
```bash
pip install -r tools/requirements.txt
```

### Usage
> **Important:** Close Arduino IDE (or its Serial Monitor / Plotter) first so the `COM` port is unlocked.

Auto-detect the ESP32 port (`CP210x` / `CH340`):
```bash
python tools/telemetry_monitor.py
```

Or specify the port explicitly:
```bash
python tools/telemetry_monitor.py --port COM9
```

---

## `flight_gcs.py` — Ground Control Station (USB & Wi-Fi UDP)

Desktop Ground Control Station (`Author: VU MINH TUAN`) built for [`firmware/FlightControlWiFi`](../firmware/FlightControlWiFi) and [`tests/04_motor_esc_test`](../tests/04_motor_esc_test) over USB Serial or Wi-Fi SoftAP (`UAV-FPV-CTRL`).

### Features
- **ARM / DISARM Safety Interlock:** Throttle slider is locked until `ARM` is explicitly enabled at `0%` throttle.
- **Emergency Kill Switch:** Bound globally to **`SPACE`** and **`ESC`**, immediately cutting all 4 ESC outputs to `1000 µs`.
- **Flight PID & Bench Motor Control:** Switch between `Flight PID` (250 Hz dual-loop auto-level) and individual bench spin modes (`ALL 4`, `M1 FR`, `M2 RR`, `M3 RL`, `M4 FL`).
- **Live Motor Trim & PID Tuning:** Adjust per-motor `M1–M4` offsets (`µs`), capture flat `Level Offset`, set indoor `Max ESC Cap`, and tune `Rate / Angle / Yaw` PID gains in real time.
- **Live 3D Airframe & Rotor Simulation:** Real-time 3D CAD orientation + spinning rotor indicators + per-motor PWM bar gauges (`M1`–`M4`) + synchronized oscilloscopes.

### Usage
```bash
python tools/flight_gcs.py --wifi
```

