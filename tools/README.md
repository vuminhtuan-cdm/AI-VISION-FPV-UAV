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
