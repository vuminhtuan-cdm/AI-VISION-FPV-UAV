# FlightControlWiFi — 250Hz Dual-Loop PID Firmware (Wi-Fi UDP + USB)

Dual-core FreeRTOS Flight Controller ported from [`FlightControl.ino`](../../FlightControl/FlightControl.ino) V29.3 for wireless control inside the **3m × 3m × 3m indoor safety cage** via [`tools/flight_gcs.py`](../../tools/flight_gcs.py).

## Architecture
- **Core 1 (`FlightPID` @ 250 Hz / 4 ms):** Reads MPU-6050 (`GPIO 21/22`), runs Complementary Filter (`0.991`), executes Dual-Loop Cascaded PID (`Angle` $\rightarrow$ `Rate` + anti-windup + 30Hz D-term LPF), mixes Quad-X motors with per-motor trim offsets, and outputs 500 Hz 14-bit PWM to `M1–M4`.
- **Core 0 (`loop`):** Hosts SoftAP Wi-Fi (`UAV-FPV-CTRL` / `12345678`, `192.168.4.1:4210`) + USB Serial commands, processes live `TRIM` & `PID` tuning packets, enforces 450 ms watchdog failsafe, and streams 25 Hz telemetry.

## Safety Limits
- **Pre-arm check:** Must be `<= 1020 µs` throttle and `< 8°` tilt.
- **Crash cutoff:** Auto-disarms in PID Flight mode if `|Roll|` or `|Pitch| > 45°`.
- **Default ESC Cap:** `1600 µs` (adjustable via GCS up to `1850 µs`).

## Usage
1. Flash [`FlightControlWiFi.ino`](FlightControlWiFi.ino) to **`ESP32 Dev Module`** via Arduino IDE (`Arduino-ESP32 3.x`).
2. Connect Laptop Wi-Fi to **`UAV-FPV-CTRL`** (password `12345678`).
3. Run:
   ```bash
   python tools/flight_gcs.py --wifi
   ```
4. Select **`Flight PID`** mode, adjust **Per-Motor Trim (`M1..M4`)** & **Level Trim**, verify motor response at low throttle on a tethered jig before free hover inside the 3m cage.
