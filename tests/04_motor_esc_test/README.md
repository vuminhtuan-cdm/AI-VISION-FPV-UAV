# Test 04: ESC & Brushless Motor Spin Test (USB & Wi-Fi GCS)

Propeller-free motor spin & rotation direction verification sketch controlled safely from [`tools/flight_gcs.py`](../../tools/flight_gcs.py) over **USB Serial** or **Wi-Fi SoftAP UDP** (`UAV-FPV-CTRL`).

---

## ⚠️ CRITICAL SAFETY RULES
1. **REMOVE ALL 4 PROPELLERS** before connecting the 3S LiPo battery.
2. **Measure the Buck DC-DC converter output (`5.0V`)** with a multimeter before connecting battery power to the flight stack.
3. **Hard Bench Cap:** Maximum ESC pulse is clamped to **`1350 µs` (35% power)** in this test firmware.
4. **Safety Interlocks:**
   - **ARM Switch:** Firmware refuses to arm unless Throttle is at `0%` (`<= 1020 µs`).
   - **Emergency Kill (`SPACE`):** Instantly locks all 4 ESCs to `1000 µs` STOP.
   - **Watchdog Failsafe:** Loss of heartbeat for `> 450 ms` automatically disarms all motors.

---

## 🔌 Motor Pinout (Quad-X Top View)

| Motor | Position | ESP32 GPIO |
| :---: | :--- | :---: |
| **M1** | Front-Right (`FR`) | `GPIO 27` |
| **M2** | Rear-Right (`RR`) | `GPIO 26` |
| **M3** | Rear-Left (`RL`) | `GPIO 25` |
| **M4** | Front-Left (`FL`) | `GPIO 33` |

---

## 🚀 How to Run

1. **Remove all propellers** from the A2212 2450KV motors.
2. Flash [`04_motor_esc_test.ino`](04_motor_esc_test.ino) via Arduino IDE (`ESP32 Dev Module`), then close Arduino IDE.
3. Launch the Laptop Ground Control Station:
   ```bash
   python tools/flight_gcs.py
   ```
4. Connect via **`USB (COM9)`** (or connect laptop Wi-Fi to **`UAV-FPV-CTRL`**, password `12345678`, and select **`Wi-Fi UDP`**).
5. Ensure Throttle is `0%`, click **`ARM MOTORS`**, select `M1` / `M2` / `M3` / `M4` (or `ALL 4`), gently raise Throttle to `10%–15%`, and record each motor's physical rotation direction (**CW** or **CCW**).
