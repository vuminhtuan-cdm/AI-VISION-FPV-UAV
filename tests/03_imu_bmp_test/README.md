# Test 03: Combined IMU (MPU-6050) + Barometer (BMP280) Verification

Combined bench-test sketch reading **both** the **MPU-6050 (0x68)** 6-DOF IMU and the **BMP280 (0x76)** barometric sensor concurrently over the shared I2C bus (`GPIO 21/22`) using **USB power only**.

## 🔌 Shared I2C Bus
- `SDA` $\rightarrow$ `GPIO 21`, `SCL` $\rightarrow$ `GPIO 22` (`400 kHz`)
- `0x68`: **MPU-6050** sampled at `250 Hz` (`4 ms`)
- `0x76`: **BMP280** sampled at `25 Hz` (`40 ms`) after an initial warm-up flush

## 🚀 Usage
1. Close [`tools/telemetry_monitor.py`](../../tools/telemetry_monitor.py) (or Serial Monitor) to free the `COM` port.
2. Flash [`03_imu_bmp_test.ino`](03_imu_bmp_test.ino) via Arduino IDE (`ESP32 Dev Module`).
3. Launch the Ground Utility:
   ```bash
   python tools/telemetry_monitor.py
   ```
   All three oscilloscopes (`ATTITUDE`, `GYRO RATE`, `BAROMETRIC ALTITUDE`) and the `3D CAD` airframe will respond simultaneously!
