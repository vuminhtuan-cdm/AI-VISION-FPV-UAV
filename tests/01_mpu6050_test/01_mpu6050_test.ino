// Test 01: MPU-6050 IMU & I2C Bus Verification (Standalone, Propeller-Free)
// Extracted sensor pipeline from FlightControl.ino (V29.3) for bench testing over USB only.
// Target: Classic ESP32 (Arduino-ESP32 2.x or 3.x)

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

static constexpr uint8_t PIN_I2C_SDA = 21;
static constexpr uint8_t PIN_I2C_SCL = 22;
static constexpr uint32_t I2C_CLOCK_HZ = 400000UL;
static constexpr uint8_t MPU6050_ADDR = 0x68;
static constexpr uint8_t GYRO_DLPF = 0x03; // 44Hz hardware digital low-pass filter

// Accelerometer calibration & level reference retained from FlightControl.ino
static constexpr float ACC_OFFSET_COUNTS[3] = {176.6980f, -71.8041f, 481.4220f};
static constexpr float ACC_G_PER_COUNT[3] = {0.000244304f, 0.000248632f, 0.000244596f};
static constexpr float FIXED_LEVEL_ROLL_DEG = 0.1f;
static constexpr float FIXED_LEVEL_PITCH_DEG = 0.15f;

static constexpr uint32_t SAMPLE_PERIOD_US = 4000;  // 250 Hz sensor loop
static constexpr uint32_t PRINT_PERIOD_MS  = 50;    // 20 Hz output for Serial Monitor / Plotter

static float gyroBiasRoll = 0.0f, gyroBiasPitch = 0.0f, gyroBiasYaw = 0.0f;
static float estimateRoll = 0.0f, estimatePitch = 0.0f;
static bool attitudeReady = false;
static uint32_t lastSampleUs = 0;
static uint32_t lastPrintMs = 0;

static void scanI2CBus() {
  Serial.println("\n [1/3] Scanning I2C Bus (SDA=21, SCL=22) ");
  uint8_t count = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      count++;
      Serial.printf("Found I2C device at 0x%02X", addr);
      if (addr == 0x68 || addr == 0x69) Serial.print(" MPU-6050 (GY-521)");
      else if (addr == 0x76 || addr == 0x77) Serial.print(" BMP280 (HW-611 Barometer)");
      Serial.println();
    }
  }
  if (count == 0) {
    Serial.println("ERROR: No I2C devices found! Check wiring (SDA/SCL/VCC/GND).");
  }
}

static bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool imuInit() {
  Serial.println("\n [2/3] Initializing MPU-6050 ");
  for (uint8_t attempt = 0; attempt < 8; attempt++) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x75); // WHO_AM_I register
    const bool ok = (Wire.endTransmission(false) == 0) && (Wire.requestFrom(MPU6050_ADDR, (uint8_t)1) == 1);
    const uint8_t who = ok ? (uint8_t)Wire.read() : 0;

    if (who == 0x68 &&
        imuWrite(0x6B, 0x00) &&        // Wake up MPU-6050
        imuWrite(0x1A, GYRO_DLPF) &&   // DLPF 44Hz
        imuWrite(0x1B, 0x08) &&        // Gyro +/- 500 deg/s (65.5 LSB/(deg/s))
        imuWrite(0x1C, 0x10)) {        // Accel +/- 8g (4096 LSB/g)
      delay(100);
      Serial.println("MPU-6050 INIT OK (WHO_AM_I = 0x68)");
      return true;
    }
    delay(180);
  }
  Serial.println("ERROR: MPU-6050 INIT FAILED!");
  return false;
}

static bool calibrateGyroDynamic() {
  Serial.println("\n [3/3] Gyro Calibration (Keep drone completely STILL!) ");
  delay(900);
  const int samples = 500;
  int valid = 0;
  double sx = 0, sy = 0, sz = 0, sxx = 0, syy = 0, szz = 0;

  for (int i = 0; i < samples; i++) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x43); // GYRO_XOUT_H
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU6050_ADDR, (uint8_t)6) != 6) {
      while (Wire.available()) Wire.read();
      delay(3);
      continue;
    }
    int16_t gx = (int16_t)((uint16_t(Wire.read()) << 8) | Wire.read());
    int16_t gy = (int16_t)((uint16_t(Wire.read()) << 8) | Wire.read());
    int16_t gz = (int16_t)((uint16_t(Wire.read()) << 8) | Wire.read());

    const double x = gx / 65.5;
    const double y = -gy / 65.5;
    const double z = gz / 65.5;
    sx += x; sy += y; sz += z;
    sxx += x * x; syy += y * y; szz += z * z;
    valid++;
    delay(3);
  }

  if (valid < 450) {
    Serial.printf("GYRO CAL FAILED: valid=%d/500\n", valid);
    return false;
  }

  const double mx = sx / valid, my = sy / valid, mz = sz / valid;
  const double stdx = sqrt(fmax(0.0, sxx / valid - mx * mx));
  const double stdy = sqrt(fmax(0.0, syy / valid - my * my));
  const double stdz = sqrt(fmax(0.0, szz / valid - mz * mz));

  if (stdx > 1.5 || stdy > 1.5 || stdz > 1.5 || fabs(mx) > 15 || fabs(my) > 15 || fabs(mz) > 15) {
    Serial.printf("GYRO CAL FAILED: drone moved! (std: %.2f, %.2f, %.2f dps)\n", stdx, stdy, stdz);
    return false;
  }

  gyroBiasRoll = (float)mx;
  gyroBiasPitch = (float)my;
  gyroBiasYaw = (float)mz;
  Serial.printf("GYRO CAL OK! Bias -> Roll: %.4f, Pitch: %.4f, Yaw: %.4f deg/s\n\n",
                gyroBiasRoll, gyroBiasPitch, gyroBiasYaw);
  return true;
}

static bool readImu(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  uint8_t b[14];
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  bool ok = (Wire.endTransmission(false) == 0) && (Wire.requestFrom(MPU6050_ADDR, (uint8_t)14) == 14);
  if (ok) {
    for (int i = 0; i < 14; i++) {
      int v = Wire.read();
      if (v < 0) { ok = false; break; }
      b[i] = (uint8_t)v;
    }
  }
  if (!ok) return false;

  auto val = [&](int i) -> int16_t { return (int16_t)(((uint16_t)b[i] << 8) | b[i + 1]); };
  ax = ((float)val(0) - ACC_OFFSET_COUNTS[0]) * ACC_G_PER_COUNT[0];
  ay = ((float)val(2) - ACC_OFFSET_COUNTS[1]) * ACC_G_PER_COUNT[1];
  az = ((float)val(4) - ACC_OFFSET_COUNTS[2]) * ACC_G_PER_COUNT[2];
  gx = val(8) / 65.5f;
  gy = val(10) / 65.5f;
  gz = val(12) / 65.5f;
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(800);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(20);
  delay(50);

  scanI2CBus();

  if (!imuInit()) {
    while (true) delay(1000);
  }

  while (!calibrateGyroDynamic()) {
    Serial.println("Retrying calibration in 1.5s...");
    delay(1500);
  }

  lastSampleUs = micros();
  lastPrintMs = millis();
}

void loop() {
  const uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - lastSampleUs) < SAMPLE_PERIOD_US) {
    return;
  }

  const float dt = (uint32_t)(nowUs - lastSampleUs) * 1e-6f;
  lastSampleUs = nowUs;

  float ax, ay, az, gx, gy, gz;
  if (!readImu(ax, ay, az, gx, gy, gz)) {
    Serial.println("WARN: I2C read error");
    delay(10);
    return;
  }

  // Body-axis mapping matching FlightControl.ino
  const float bodyAx = -ax;
  const float bodyAy = ay;
  const float bodyAz = az;
  const float accRoll  = atan2f(bodyAy, sqrtf(bodyAx * bodyAx + bodyAz * bodyAz)) * RAD_TO_DEG;
  const float accPitch = atan2f(-bodyAx, sqrtf(bodyAy * bodyAy + bodyAz * bodyAz)) * RAD_TO_DEG;

  const float rateRoll  = gx - gyroBiasRoll;
  const float ratePitch = -gy - gyroBiasPitch;
  const float rateYaw   = gz - gyroBiasYaw;

  if (!attitudeReady) {
    estimateRoll = accRoll;
    estimatePitch = accPitch;
    attitudeReady = true;
  }

  const float alpha = constrain(powf(0.991f, dt / 0.004f), 0.0f, 1.0f);
  estimateRoll  = constrain(alpha * (estimateRoll + rateRoll * dt) + (1.0f - alpha) * accRoll, -60.0f, 60.0f);
  estimatePitch = constrain(alpha * (estimatePitch + ratePitch * dt) + (1.0f - alpha) * accPitch, -60.0f, 60.0f);

  const float rollLevel  = estimateRoll - FIXED_LEVEL_ROLL_DEG;
  const float pitchLevel = estimatePitch - FIXED_LEVEL_PITCH_DEG;

  const uint32_t nowMs = millis();
  if (nowMs - lastPrintMs >= PRINT_PERIOD_MS) {
    lastPrintMs = nowMs;
    // Plotter-friendly format (works in both Serial Monitor & Serial Plotter)
    Serial.printf("Roll:%.2f,Pitch:%.2f,RateYaw:%.2f\n", rollLevel, pitchLevel, rateYaw);
  }
}
