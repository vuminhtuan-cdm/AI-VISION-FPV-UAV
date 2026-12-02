# Test 02: BMP280 (HW-611) Barometer & Altitude Verification

Standalone bare-metal I2C test sketch for the **HW-611 (BMP280)** barometric pressure sensor on the **ESP32 (38-pin)** using **USB power only** and **no external libraries**.

---

## ⚠️ Safety Requirements
- **Remove all propellers** before placing the airframe on the test bench.
- **Disconnect the 3S LiPo battery.** Power the ESP32 exclusively via the Micro-USB cable.

---

## 🔌 Hardware Wiring (Shared I2C Bus)

| Signal | ESP32 Pin | Details |
| :--- | :---: | :--- |
| **SDA** | `GPIO 21` | Shared I2C Data (`400 kHz`) |
| **SCL** | `GPIO 22` | Shared I2C Clock |
| **Address** | `0x76` *(or `0x77`)* | Auto-probed on boot (`ChipID = 0x58` / `0x60`) |

---

## 🚀 How to Run

1. Open [`02_bmp280_test.ino`](02_bmp280_test.ino) in **Arduino IDE**.
2. Select **`ESP32 Dev Module`** (or `NodeMCU-32S`) and your active **`COM`** port (e.g., `COM9`).
3. Click **Upload**.
4. Open **Serial Monitor** (`115200 baud`) and press **`RST`** while keeping the drone stationary on the table for ~2 seconds to establish the ground pressure baseline (`0.00 m`).
5. Switch to **Serial Plotter** (`115200 baud`), then slowly lift the drone ~1 meter upward and lower it back down to observe `Alt_m` and `SmoothAlt_m`.

---

## 📊 Expected Output

### 1. Boot & Baseline Calibration (Serial Monitor @ `115200 baud`)
```text
--- [1/3] Detecting BMP280 on I2C (SDA=21, SCL=22) ---
Detected sensor at 0x76 (ChipID = 0x58 -> BMP280)
BMP280 INIT OK (16x Oversampling, IIR Filter x16)

--- [2/3] Calibrating Ground Baseline (Keep drone on table!) ---
Baseline OK -> Pressure: 1010.xx hPa | Temp: 29.xx C | Zero Alt: 0.00 m
```

### 2. Relative Altitude Stream (`20 Hz`)
```text
Alt_m:0.01,SmoothAlt_m:0.00
```
- When lifted ~1.0 m above the starting table level, `SmoothAlt_m` should rise smoothly toward `~+1.00` m and return near `0.00` m when placed back down (minor `±0.10–0.20 m` drift over time is normal for barometric pressure sensors due to ambient air currents/HVAC).

---

## ⚙️ Sensor Configuration
- **Driver:** Direct Bosch datasheet register driver (`0x88..0x9F` calibration NVM, `0xF7..0xFC` 20-bit burst read)
- **Oversampling:** Temperature `2x`, Pressure `16x` (Ultra-high resolution)
- **Hardware IIR Filter:** Coefficient `16` (`0xF5 = 0x10`), Normal mode (`0.5 ms` standby)
