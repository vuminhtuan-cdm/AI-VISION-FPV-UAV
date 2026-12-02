# Test 01: MPU-6050 IMU & I2C Bus Verification

Standalone bench-test sketch to verify the **GY-521 (MPU-6050)** 6-DOF IMU, I2C bus health, startup gyro calibration, and Complementary Filter attitude estimation on the **ESP32 (38-pin)** using **USB power only**.

> **Why standalone?**  
> In the main `FlightControl` firmware, attitude estimation (`roll` / `pitch`) is gated behind valid RC receiver signals on `CH1/2/3/5/6`. This test isolates the I2C sensor pipeline so you can verify orientation and axis signs safely over USB without powering the RC receiver, ESCs, or motors.

---

## ⚠️ Safety Requirements
- **Remove all propellers** before placing the airframe on the test bench.
- **Disconnect the 3S LiPo battery.** Power the ESP32 exclusively via the Micro-USB cable.
- Keep the airframe **completely stationary** on a flat surface during the 2–3 second startup calibration.

---

## 🔌 Hardware Wiring (I2C Bus)

| Signal | ESP32 Pin | Details |
| :--- | :---: | :--- |
| **SDA** | `GPIO 21` | I2C Data (`400 kHz`, `20 ms` timeout) |
| **SCL** | `GPIO 22` | I2C Clock |
| **VCC** | `5.0V` / `3.3V` | Check module regulator compatibility |
| **GND** | `GND` | Common ground with ESP32 |

*Default I2C addresses scanned on boot:*
- `0x68` (or `0x69`): **MPU-6050** (GY-521 IMU)
- `0x76` (or `0x77`): **BMP280** (HW-611 Barometer, if wired to the same bus)

---

## 🚀 How to Run

1. Open [`01_mpu6050_test.ino`](01_mpu6050_test.ino) in **Arduino IDE**.
2. Select the target board:
   - `Tools` → `Board` → `esp32` → **`NodeMCU-32S`** (or **`ESP32 Dev Module`**)
   - `Tools` → `Port` → Select your active **`COM`** port.
3. Click **Upload** (if stuck on `Connecting...`, hold the `BOOT` button on the ESP32 for ~1–2 seconds).
4. Open **Serial Monitor** at **`115200 baud`** and press the `RST` button on the ESP32 while keeping the drone still.

---

## 📊 Expected Output

### 1. Boot & Calibration Sequence (Serial Monitor @ `115200 baud`)
```text
--- [1/3] Scanning I2C Bus (SDA=21, SCL=22) ---
Found I2C device at 0x68  -> MPU-6050 (GY-521)

--- [2/3] Initializing MPU-6050 ---
MPU-6050 INIT OK (WHO_AM_I = 0x68)

--- [3/3] Gyro Calibration (Keep drone completely STILL!) ---
GYRO CAL OK! Bias -> Roll: ... , Pitch: ... , Yaw: ... deg/s
```

### 2. Real-Time Attitude Stream (`20 Hz` print / `250 Hz` internal sampling)
```text
Roll:0.02,Pitch:-0.01,RateYaw:0.05
```
- **Serial Plotter Verification:** Close Serial Monitor and open **Serial Plotter** (`115200 baud`). Tilt the airframe left/right (`Roll`), pitch forward/backward (`Pitch`), and rotate clockwise/counter-clockwise (`RateYaw`) to confirm smooth, responsive curves without I2C read errors.

---

## ⚙️ Sensor Pipeline Parameters (Matched to `FlightControl.ino`)
- **Gyroscope:** `±500 °/s` (`65.5 LSB/(°/s)`), DLPF `0x03` (`44 Hz`)
- **Accelerometer:** `±8g` (`4096 LSB/g`), pre-calibrated axis offsets applied
- **Sensor Fusion:** Complementary filter (`alpha = 0.991` at `dt = 4 ms`)
- **Level Reference Offset:** `Roll = 0.10°`, `Pitch = 0.15°`
