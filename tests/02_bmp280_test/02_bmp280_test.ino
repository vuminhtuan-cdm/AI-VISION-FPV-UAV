// Test 02: BMP280 (HW-611) Barometer & Relative Altitude Verification
// Bare-metal I2C register driver (no external libraries required).
// Target: Classic ESP32 (USB power only, propellers removed).

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

static constexpr uint8_t PIN_I2C_SDA = 21;
static constexpr uint8_t PIN_I2C_SCL = 22;
static constexpr uint32_t I2C_CLOCK_HZ = 400000UL;
static constexpr uint32_t PRINT_PERIOD_MS = 50; // 20 Hz streaming

static uint8_t bmpAddr = 0x76;

// Factory trimming parameters stored inside BMP280 NVM (0x88..0x9F)
static uint16_t dig_T1 = 0, dig_P1 = 0;
static int16_t dig_T2 = 0, dig_T3 = 0;
static int16_t dig_P2 = 0, dig_P3 = 0, dig_P4 = 0, dig_P5 = 0;
static int16_t dig_P6 = 0, dig_P7 = 0, dig_P8 = 0, dig_P9 = 0;

static double basePressureHpa = 1013.25;
static float smoothAltM = 0.0f;
static bool altInitialized = false;
static uint32_t lastPrintMs = 0;

static bool bmpReadReg(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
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

static bool bmpWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool bmpInit() {
  Serial.println("\n--- [1/3] Detecting BMP280 on I2C (SDA=21, SCL=22) ---");
  const uint8_t candidates[2] = {0x76, 0x77};
  uint8_t chipId = 0;
  bool found = false;

  for (uint8_t addr : candidates) {
    if (bmpReadReg(addr, 0xD0, &chipId, 1)) {
      if (chipId == 0x58 || chipId == 0x56 || chipId == 0x57 || chipId == 0x60) {
        bmpAddr = addr;
        found = true;
        break;
      }
    }
  }

  if (!found) {
    Serial.println("ERROR: BMP280 not found at 0x76 or 0x77!");
    return false;
  }

  Serial.printf("Detected sensor at 0x%02X (ChipID = 0x%02X -> %s)\n",
                bmpAddr, chipId, (chipId == 0x60) ? "BME280 compatible" : "BMP280");

  // Soft reset and wait for NVM copy
  bmpWriteReg(bmpAddr, 0xE0, 0xB6);
  delay(20);

  // Read 24-byte factory calibration table (Little-Endian)
  uint8_t cal[24];
  if (!bmpReadReg(bmpAddr, 0x88, cal, 24)) {
    Serial.println("ERROR: Failed to read BMP280 calibration coefficients!");
    return false;
  }

  auto u16 = [&](int i) -> uint16_t { return (uint16_t)((uint16_t)cal[i + 1] << 8) | cal[i]; };
  auto s16 = [&](int i) -> int16_t { return (int16_t)u16(i); };

  dig_T1 = u16(0);
  dig_T2 = s16(2);
  dig_T3 = s16(4);
  dig_P1 = u16(6);
  dig_P2 = s16(8);
  dig_P3 = s16(10);
  dig_P4 = s16(12);
  dig_P5 = s16(14);
  dig_P6 = s16(16);
  dig_P7 = s16(18);
  dig_P8 = s16(20);
  dig_P9 = s16(22);

  // Configure for indoor/UAV altitude hold:
  // 0xF5 config: t_sb = 0.5 ms (000), IIR filter = 16 (100) -> 0x10
  // 0xF4 ctrl_meas: osrs_t = x2 (010), osrs_p = x16 (101), mode = Normal (11) -> 0x57
  if (!bmpWriteReg(bmpAddr, 0xF5, 0x10) || !bmpWriteReg(bmpAddr, 0xF4, 0x57)) {
    Serial.println("ERROR: Failed to configure BMP280 registers!");
    return false;
  }

  delay(80);
  Serial.println("BMP280 INIT OK (16x Oversampling, IIR Filter x16)");
  return true;
}

static bool readBmp280(double &tempC, double &pressHpa) {
  uint8_t b[6];
  if (!bmpReadReg(bmpAddr, 0xF7, b, 6)) return false;

  const int32_t adc_P = ((int32_t)b[0] << 12) | ((int32_t)b[1] << 4) | ((int32_t)b[2] >> 4);
  const int32_t adc_T = ((int32_t)b[3] << 12) | ((int32_t)b[4] << 4) | ((int32_t)b[5] >> 4);
  if (adc_P == 0x80000 || adc_T == 0x80000) return false;

  // Bosch BMP280 Datasheet Compensation Formulas
  double var1 = (((double)adc_T) / 16384.0 - ((double)dig_T1) / 1024.0) * ((double)dig_T2);
  double var2 = ((((double)adc_T) / 131072.0 - ((double)dig_T1) / 8192.0) *
                 (((double)adc_T) / 131072.0 - ((double)dig_T1) / 8192.0)) * ((double)dig_T3);
  const double t_fine = var1 + var2;
  tempC = t_fine / 5120.0;

  var1 = (t_fine / 2.0) - 64000.0;
  var2 = var1 * var1 * ((double)dig_P6) / 32768.0;
  var2 = var2 + var1 * ((double)dig_P5) * 2.0;
  var2 = (var2 / 4.0) + (((double)dig_P4) * 65536.0);
  var1 = (((double)dig_P3) * var1 * var1 / 524288.0 + ((double)dig_P2) * var1) / 524288.0;
  var1 = (1.0 + var1 / 32768.0) * ((double)dig_P1);
  if (fabs(var1) < 1e-9) return false;

  double p = 1048576.0 - (double)adc_P;
  p = (p - (var2 / 4096.0)) * 6250.0 / var1;
  var1 = ((double)dig_P9) * p * p / 2147483648.0;
  var2 = p * ((double)dig_P8) / 32768.0;
  const double pressPa = p + (var1 + var2 + ((double)dig_P7)) / 16.0;
  pressHpa = pressPa / 100.0;
  return isfinite(tempC) && isfinite(pressHpa) && pressHpa > 300.0 && pressHpa < 1200.0;
}

static bool calibrateGroundBaseline() {
  Serial.println("\n [2/3] Calibrating Ground Baseline (Keep drone on table!) ");
  delay(200);

  const int samples = 40;
  int valid = 0;
  double sumP = 0.0, sumT = 0.0;

  for (int i = 0; i < samples; i++) {
    double t = 0.0, p = 0.0;
    if (readBmp280(t, p)) {
      sumP += p;
      sumT += t;
      valid++;
    }
    delay(40);
  }

  if (valid < 30) {
    Serial.printf("ERROR: Baseline calibration failed (%d/40 valid)\n", valid);
    return false;
  }

  basePressureHpa = sumP / valid;
  const double avgTemp = sumT / valid;
  Serial.printf("Baseline OK -> Pressure: %.2f hPa | Temp: %.2f C | Zero Alt: 0.00 m\n",
                basePressureHpa, avgTemp);
  Serial.println("\n [3/3] Streaming Relative Altitude (Lift drone up ~1m to test!) \n");
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(800);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(20);
  delay(50);

  if (!bmpInit() || !calibrateGroundBaseline()) {
    while (true) delay(1000);
  }

  lastPrintMs = millis();
}

void loop() {
  const uint32_t nowMs = millis();
  if (nowMs - lastPrintMs < PRINT_PERIOD_MS) {
    return;
  }
  lastPrintMs = nowMs;

  double tempC = 0.0, pressHpa = 0.0;
  if (!readBmp280(tempC, pressHpa)) {
    Serial.println("WARN: BMP280 I2C read error");
    return;
  }

  // Hypsometric equation for relative altitude above startup reference (meters)
  const float relAltM = (float)(44330.0 * (1.0 - pow(pressHpa / basePressureHpa, 0.190294957)));

  if (!altInitialized) {
    smoothAltM = relAltM;
    altInitialized = true;
  } else {
    smoothAltM = 0.85f * smoothAltM + 0.15f * relAltM;
  }

  Serial.printf("Alt_m:%.2f,SmoothAlt_m:%.2f\n", relAltM, smoothAltM);
}
