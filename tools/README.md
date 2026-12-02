# Telemetry & Ground Station Tools

Engineering utilities for real-time flight controller sensor inspection and debugging.

---

## `telemetry_monitor.py` — Native UAV Flight Telemetry Inspector

A lightweight 60 FPS desktop ground utility (native Windows `ttk` theme + Tkinter Canvas + background PySerial thread) designed like standard avionics/embedded tools (Betaflight Sensors / STM32CubeMonitor) to inspect `Roll:<deg>,Pitch:<deg>,RateYaw:<dps>` from [`tests/01_mpu6050_test`](../tests/01_mpu6050_test).

### Features
- **Dual Attitude Reference (`3D CAD` / `Horizon`):**
  - **`3D CAD` (Default):** Clean wireframe/solid Quad-X frame (`M1`–`M4`) with rotor disc rings, ground projection shadow, and corner `XYZ` coordinate triad.
  - **`Horizon`:** Restrained avionics Artificial Horizon with pitch ladder (`±20°`) and top Roll bank-angle scale (`±45°`).
- **Dual Synchronized Oscilloscopes:**
  - **Top (`ATTITUDE [deg]`):** Dedicated `Roll` and `Pitch` traces (`Auto`, `±15°`, `±45°`, `±90°`).
  - **Bottom (`GYRO ANGULAR RATE [deg/s]`):** Dedicated `YawRate` trace (`Auto`, `±30`, `±120`, `±250`) so high angular rates never squash tilt angle precision.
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
