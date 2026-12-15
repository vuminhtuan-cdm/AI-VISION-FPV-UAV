// Test 03: Combined IMU (MPU-6050) + Barometer (BMP280) Verification
// Streams Attitude (Roll, Pitch, RateYaw) and Barometric Altitude (Alt_m, SmoothAlt_m)
// simultaneously on the shared I2C bus (GPIO 21/22) over USB only.
// Target: Classic ESP32 (Propellers removed, LiPo disconnected).

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

static constexpr uint8_t PIN_I2C_SDA = 21;
static constexpr uint8_t PIN_I2C_SCL = 22;
static constexpr uint32_t I2C_CLOCK_HZ = 400000UL;
static constexpr uint8_t MPU6050_ADDR = 0x68;
static constexpr uint8_t GYRO_DLPF = 0x03;

// MPU-6050 calibration retained from FlightControl.ino
static constexpr float ACC_OFFSET_COUNTS[3] = {176.6980f, -71.8041f, 481.4220f};
static constexpr float ACC_G_PER_COUNT[3] = {0.000244304f, 0.000248632f, 0.000244596f};
static constexpr float FIXED_LEVEL_ROLL_DEG = 0.1f;
static constexpr float FIXED_LEVEL_PITCH_DEG = 0.15f;

static constexpr uint32_t IMU_PERIOD_US = 4000;   // 250 Hz IMU loop
static constexpr uint32_t BARO_PERIOD_MS = 40;    // 25 Hz Baro polling
static constexpr uint32_t PRINT_PERIOD_MS = 50;   // 20 Hz Telemetry stream

// IMU State
static float gyroBiasRoll = 0.0f, gyroBiasPitch = 0.0f, gyroBiasYaw = 0.0f;
static float estimateRoll = 0.0f, estimatePitch = 0.0f;
static bool attitudeReady = false;

// BMP280 State
static uint8_t bmpAddr = 0x76;
static uint16_t dig_T1 = 0, dig_P1 = 0;
static int16_t dig_T2 = 0, dig_T3 = 0;
static int16_t dig_P2 = 0, dig_P3 = 0, dig_P4 = 0, dig_P5 = 0;
static int16_t dig_P6 = 0, dig_P7 = 0, dig_P8 = 0, dig_P9 = 0;
static double basePressureHpa = 1013.25;
static float relAltM = 0.0f, smoothAltM = 0.0f;
static bool altInitialized = false;

static uint32_t lastImuUs = 0, lastBaroMs = 0, lastPrintMs = 0;

static bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) {
    int v = Wire.read();
    if (v < 0) return false;
    buf[i] = (uint8_t)v;
  }
  return true;
}

static bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool imuInit() {
  uint8_t who = 0;
  for (uint8_t i = 0; i < 8; i++) {
    if (i2cRead(MPU6050_ADDR, 0x75, &who, 1) && who == 0x68 &&
        i2cWrite(MPU6050_ADDR, 0x6B, 0x00) &&
        i2cWrite(MPU6050_ADDR, 0x1A, GYRO_DLPF) &&
        i2cWrite(MPU6050_ADDR, 0x1B, 0x08) &&
        i2cWrite(MPU6050_ADDR, 0x1C, 0x10)) {
      delay(80);
      Serial.println("MPU-6050 INIT OK (0x68)");
      return true;
    }
    delay(150);
  }
  Serial.println("ERROR: MPU-6050 INIT FAILED!");
  return false;
}

static bool bmpInit() {
  uint8_t chipId = 0;
  bool found = false;
  for (uint8_t addr : {uint8_t(0x76), uint8_t(0x77)}) {
    if (i2cRead(addr, 0xD0, &chipId, 1) &&
        (chipId == 0x58 || chipId == 0x56 || chipId == 0x57 || chipId == 0x60)) {
      bmpAddr = addr;
      found = true;
      break;
    }
  }
  if (!found) {
    Serial.println("ERROR: BMP280 not found at 0x76 or 0x77!");
    return false;
  }

  i2cWrite(bmpAddr, 0xE0, 0xB6);
  delay(20);

  uint8_t cal[24];
  if (!i2cRead(bmpAddr, 0x88, cal, 24)) return false;
  auto u16 = [&](int i) -> uint16_t { return (uint16_t)((uint16_t)cal[i + 1] << 8) | cal[i]; };
  auto s16 = [&](int i) -> int16_t { return (int16_t)u16(i); };

  dig_T1 = u16(0); dig_T2 = s16(2); dig_T3 = s16(4);
  dig_P1 = u16(6); dig_P2 = s16(8); dig_P3 = s16(10);
  dig_P4 = s16(12); dig_P5 = s16(14); dig_P6 = s16(16);
  dig_P7 = s16(18); dig_P8 = s16(20); dig_P9 = s16(22);

  if (!i2cWrite(bmpAddr, 0xF5, 0x10) || !i2cWrite(bmpAddr, 0xF4, 0x57)) return false;
  delay(80);
  Serial.printf("BMP280 INIT OK (0x%02X, ChipID=0x%02X)\n", bmpAddr, chipId);
  return true;
}

static bool readBmp280(double &pressHpa) {
  uint8_t b[6];
  if (!i2cRead(bmpAddr, 0xF7, b, 6)) return false;
  const int32_t adc_P = ((int32_t)b[0] << 12) | ((int32_t)b[1] << 4) | ((int32_t)b[2] >> 4);
  const int32_t adc_T = ((int32_t)b[3] << 12) | ((int32_t)b[4] << 4) | ((int32_t)b[5] >> 4);
  if (adc_P == 0x80000 || adc_T == 0x80000) return false;

  double var1 = (((double)adc_T) / 16384.0 - ((double)dig_T1) / 1024.0) * ((double)dig_T2);
  double var2 = ((((double)adc_T) / 131072.0 - ((double)dig_T1) / 8192.0) *
                 (((double)adc_T) / 131072.0 - ((double)dig_T1) / 8192.0)) * ((double)dig_T3);
  const double t_fine = var1 + var2;

  var1 = (t_fine / 2.0) - 64000.0;
  var2 = var1 * var1 * ((double)dig_P6) / 32768.0 + var1 * ((double)dig_P5) * 2.0;
  var2 = (var2 / 4.0) + (((double)dig_P4) * 65536.0);
  var1 = (((double)dig_P3) * var1 * var1 / 524288.0 + ((double)dig_P2) * var1) / 524288.0;
  var1 = (1.0 + var1 / 32768.0) * ((double)dig_P1);
  if (fabs(var1) < 1e-9) return false;

  double p = 1048576.0 - (double)adc_P;
  p = (p - (var2 / 4096.0)) * 6250.0 / var1;
  var1 = ((double)dig_P9) * p * p / 2147483648.0;
  var2 = p * ((double)dig_P8) / 32768.0;
  pressHpa = (p + (var1 + var2 + ((double)dig_P7)) / 16.0) / 100.0;
  return isfinite(pressHpa) && pressHpa > 300.0 && pressHpa < 1200.0;
}

static bool calibrateAll() {
  Serial.println("Calibrating Gyro & Baro baseline (Keep drone STILL on table)...");
  delay(900);

  // Flush initial BMP280 IIR filter samples during warm-up
  for (int i = 0; i < 20; i++) {
    double dummy = 0.0;
    readBmp280(dummy);
    delay(40);
  }

  const int samples = 500;
  int validG = 0, validP = 0;
  double sx = 0, sy = 0, sz = 0, sxx = 0, syy = 0, szz = 0, sumP = 0;

  for (int i = 0; i < samples; i++) {
    uint8_t gb[6];
    if (i2cRead(MPU6050_ADDR, 0x43, gb, 6)) {
      int16_t gx = (int16_t)((uint16_t(gb[0]) << 8) | gb[1]);
      int16_t gy = (int16_t)((uint16_t(gb[2]) << 8) | gb[3]);
      int16_t gz = (int16_t)((uint16_t(gb[4]) << 8) | gb[5]);
      const double x = gx / 65.5, y = -gy / 65.5, z = gz / 65.5;
      sx += x; sy += y; sz += z;
      sxx += x * x; syy += y * y; szz += z * z;
      validG++;
    }
    if (i % 10 == 0) {
      double p = 0.0;
      if (readBmp280(p)) {
        sumP += p;
        validP++;
      }
    }
    delay(3);
  }

  if (validG < 450 || validP < 35) {
    Serial.println("CAL FAILED: I2C read count too low");
    return false;
  }

  const double mx = sx / validG, my = sy / validG, mz = sz / validG;
  const double stdx = sqrt(fmax(0.0, sxx / validG - mx * mx));
  const double stdy = sqrt(fmax(0.0, syy / validG - my * my));
  const double stdz = sqrt(fmax(0.0, szz / validG - mz * mz));
  if (stdx > 1.5 || stdy > 1.5 || stdz > 1.5) {
    Serial.println("CAL FAILED: Drone moved during calibration!");
    return false;
  }

  gyroBiasRoll = (float)mx;
  gyroBiasPitch = (float)my;
  gyroBiasYaw = (float)mz;
  basePressureHpa = sumP / validP;

  Serial.printf("GYRO CAL OK! Bias -> Roll: %.4f, Pitch: %.4f, Yaw: %.4f deg/s\n",
                gyroBiasRoll, gyroBiasPitch, gyroBiasYaw);
  Serial.printf("Baseline OK -> Pressure: %.2f hPa | Zero Alt: 0.00 m\n", basePressureHpa);
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(800);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(20);
  delay(50);

  if (!imuInit() || !bmpInit()) {
    while (true) delay(1000);
  }

  while (!calibrateAll()) {
    Serial.println("Retrying in 1.5s...");
    delay(1500);
  }

  lastImuUs = micros();
  lastBaroMs = lastPrintMs = millis();
}

void loop() {
  const uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - lastImuUs) >= IMU_PERIOD_US) {
    const float dt = (uint32_t)(nowUs - lastImuUs) * 1e-6f;
    lastImuUs = nowUs;

    uint8_t b[14];
    if (i2cRead(MPU6050_ADDR, 0x3B, b, 14)) {
      auto val = [&](int i) -> int16_t { return (int16_t)(((uint16_t)b[i] << 8) | b[i + 1]); };
      const float ax = ((float)val(0) - ACC_OFFSET_COUNTS[0]) * ACC_G_PER_COUNT[0];
      const float ay = ((float)val(2) - ACC_OFFSET_COUNTS[1]) * ACC_G_PER_COUNT[1];
      const float az = ((float)val(4) - ACC_OFFSET_COUNTS[2]) * ACC_G_PER_COUNT[2];
      const float gx = val(8) / 65.5f, gy = val(10) / 65.5f, gz = val(12) / 65.5f;

      const float bodyAx = -ax, bodyAy = ay, bodyAz = az;
      const float accRoll  = atan2f(bodyAy, sqrtf(bodyAx * bodyAx + bodyAz * bodyAz)) * RAD_TO_DEG;
      const float accPitch = atan2f(-bodyAx, sqrtf(bodyAy * bodyAy + bodyAz * bodyAz)) * RAD_TO_DEG;
      const float rateRoll = gx - gyroBiasRoll;
      const float ratePitch = -gy - gyroBiasPitch;
      const float rateYaw = gz - gyroBiasYaw;

      if (!attitudeReady) {
        estimateRoll = accRoll;
        estimatePitch = accPitch;
        attitudeReady = true;
      }

      const float alpha = constrain(powf(0.991f, dt / 0.004f), 0.0f, 1.0f);
      estimateRoll  = constrain(alpha * (estimateRoll + rateRoll * dt) + (1.0f - alpha) * accRoll, -60.0f, 60.0f);
      estimatePitch = constrain(alpha * (estimatePitch + ratePitch * dt) + (1.0f - alpha) * accPitch, -60.0f, 60.0f);

      const uint32_t nowMs = millis();
      if (nowMs - lastBaroMs >= BARO_PERIOD_MS) {
        lastBaroMs = nowMs;
        double pressHpa = 0.0;
        if (readBmp280(pressHpa)) {
          relAltM = (float)(44330.0 * (1.0 - pow(pressHpa / basePressureHpa, 0.190294957)));
          if (!altInitialized) {
            smoothAltM = relAltM;
            altInitialized = true;
          } else {
            smoothAltM = 0.85f * smoothAltM + 0.15f * relAltM;
          }
        }
      }

      if (nowMs - lastPrintMs >= PRINT_PERIOD_MS) {
        lastPrintMs = nowMs;
        Serial.printf("Roll:%.2f,Pitch:%.2f,RateYaw:%.2f,Alt_m:%.2f,SmoothAlt_m:%.2f\n",
                      estimateRoll - FIXED_LEVEL_ROLL_DEG,
                      estimatePitch - FIXED_LEVEL_PITCH_DEG,
                      rateYaw, relAltM, smoothAltM);
      }
    }
  }
}
