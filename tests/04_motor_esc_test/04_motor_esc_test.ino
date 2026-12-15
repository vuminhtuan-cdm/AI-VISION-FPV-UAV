// Test 04: ESC & Brushless Motor Spin Test (USB Serial + Wi-Fi UDP)
// Target: Classic ESP32 (Arduino-ESP32 3.x)
//
// CRITICAL SAFETY RULES:
//   1. REMOVE ALL PROPELLERS before powering ESCs with the 3S LiPo battery.
//   2. Verify Buck converter output is 5.0V before connecting LiPo.
//   3. Bench output is hard-capped at 1350 us (35% power) for safe direction checks.
//   4. 450 ms communication watchdog automatically DISARMS and cuts motors to 1000 us.

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
#include <string.h>

#if !defined(CONFIG_IDF_TARGET_ESP32)
#error This build targets classic ESP32
#endif

// Hardware pins matched to FlightControl.ino
static constexpr uint8_t ESC_PINS[4] = {27, 26, 25, 33}; // M1 FR, M2 RR, M3 RL, M4 FL
static constexpr uint8_t PIN_I2C_SDA = 21;
static constexpr uint8_t PIN_I2C_SCL = 22;
static constexpr uint8_t MPU6050_ADDR = 0x68;
static constexpr uint8_t GYRO_DLPF = 0x03;

// ESC PWM & safety limits
static constexpr uint16_t ESC_STOP_US = 1000;
static constexpr uint16_t ESC_BENCH_MAX_US = 1350; // Safe 35% cap for prop-free bench testing
static constexpr uint32_t WATCHDOG_MS = 450;

// Wi-Fi SoftAP configuration for wireless Laptop GCS
static constexpr char AP_SSID[] = "UAV-FPV-CTRL";
static constexpr char AP_PASS[] = "12345678";
static constexpr uint16_t UDP_PORT = 4210;

// IMU calibration retained from FlightControl.ino
static constexpr float ACC_OFFSET_COUNTS[3] = {176.6980f, -71.8041f, 481.4220f};
static constexpr float ACC_G_PER_COUNT[3] = {0.000244304f, 0.000248632f, 0.000244596f};
static constexpr float FIXED_LEVEL_ROLL_DEG = 0.1f;
static constexpr float FIXED_LEVEL_PITCH_DEG = 0.15f;

static WiFiUDP udp;
static IPAddress peerIp;
static uint16_t peerPort = 0;
static bool hasUdpPeer = false;

static bool escReady = false, imuReady = false, gyroCalibrated = false;
static float gyroBiasRoll = 0.0f, gyroBiasPitch = 0.0f, gyroBiasYaw = 0.0f;
static float estimateRoll = 0.0f, estimatePitch = 0.0f;
static bool attitudeReady = false;
static float rollLevel = 0.0f, pitchLevel = 0.0f, rateYaw = 0.0f;

static bool armed = false;
static uint8_t motorTarget = 0; // 0=ALL, 1=M1, 2=M2, 3=M3, 4=M4
static uint16_t cmdThrUs = ESC_STOP_US;
static uint16_t escUs[4] = {ESC_STOP_US, ESC_STOP_US, ESC_STOP_US, ESC_STOP_US};
static uint32_t lastCmdMs = 0, lastImuUs = 0, lastTlmMs = 0;
static char usbBuf[128];
static size_t usbLen = 0;

static uint32_t escPulseToDuty(uint16_t us) {
  return ((uint64_t)us * 16384ULL) / 2000ULL;
}

static void writeEscAll(uint16_t m0, uint16_t m1, uint16_t m2, uint16_t m3) {
  const uint16_t req[4] = {m0, m1, m2, m3};
  for (int i = 0; i < 4; i++) {
    escUs[i] = armed ? constrain(req[i], ESC_STOP_US, ESC_BENCH_MAX_US) : ESC_STOP_US;
    if (escReady) {
      ledcWrite(ESC_PINS[i], escPulseToDuty(escUs[i]));
    }
  }
}

static void emergencyKill(const char *reason) {
  armed = false;
  cmdThrUs = ESC_STOP_US;
  writeEscAll(ESC_STOP_US, ESC_STOP_US, ESC_STOP_US, ESC_STOP_US);
  if (reason && reason[0]) {
    Serial.println(reason);
    if (hasUdpPeer) {
      udp.beginPacket(peerIp, peerPort);
      udp.print(reason);
      udp.print("\n");
      udp.endPacket();
    }
  }
}

static bool initEsc() {
  bool ok = true;
  for (int i = 0; i < 4; i++) {
    if (!ledcAttach(ESC_PINS[i], 500, 14)) ok = false;
    if (!ledcWrite(ESC_PINS[i], escPulseToDuty(ESC_STOP_US))) ok = false;
  }
  return ok;
}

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
  for (uint8_t i = 0; i < 6; i++) {
    if (i2cRead(MPU6050_ADDR, 0x75, &who, 1) && who == 0x68 &&
        i2cWrite(MPU6050_ADDR, 0x6B, 0x00) &&
        i2cWrite(MPU6050_ADDR, 0x1A, GYRO_DLPF) &&
        i2cWrite(MPU6050_ADDR, 0x1B, 0x08) &&
        i2cWrite(MPU6050_ADDR, 0x1C, 0x10)) {
      delay(80);
      return true;
    }
    delay(150);
  }
  return false;
}

static bool calibrateGyro() {
  delay(600);
  const int samples = 350;
  int valid = 0;
  double sx = 0, sy = 0, sz = 0, sxx = 0, syy = 0, szz = 0;
  for (int i = 0; i < samples; i++) {
    uint8_t gb[6];
    if (i2cRead(MPU6050_ADDR, 0x43, gb, 6)) {
      int16_t gx = (int16_t)((uint16_t(gb[0]) << 8) | gb[1]);
      int16_t gy = (int16_t)((uint16_t(gb[2]) << 8) | gb[3]);
      int16_t gz = (int16_t)((uint16_t(gb[4]) << 8) | gb[5]);
      const double x = gx / 65.5, y = -gy / 65.5, z = gz / 65.5;
      sx += x; sy += y; sz += z;
      sxx += x * x; syy += y * y; szz += z * z;
      valid++;
    }
    delay(3);
  }
  if (valid < 300) return false;
  const double mx = sx / valid, my = sy / valid, mz = sz / valid;
  const double stdx = sqrt(fmax(0.0, sxx / valid - mx * mx));
  const double stdy = sqrt(fmax(0.0, syy / valid - my * my));
  const double stdz = sqrt(fmax(0.0, szz / valid - mz * mz));
  if (stdx > 1.8 || stdy > 1.8 || stdz > 1.8) return false;
  gyroBiasRoll = (float)mx;
  gyroBiasPitch = (float)my;
  gyroBiasYaw = (float)mz;
  return true;
}

static void handleCommandLine(const char *line) {
  if (strncmp(line, "KILL", 4) == 0) {
    emergencyKill("EVENT: EMERGENCY KILL RECEIVED -> MOTORS LOCKED");
    return;
  }

  int reqArm = 0, reqMode = 0, reqThr = ESC_STOP_US, r = 0, p = 0, y = 0;
  if (sscanf(line, "CMD,%d,%d,%d,%d,%d,%d", &reqArm, &reqMode, &reqThr, &r, &p, &y) >= 3) {
    lastCmdMs = millis();

    if (reqArm == 0) {
      if (armed) {
        armed = false;
        cmdThrUs = ESC_STOP_US;
        writeEscAll(ESC_STOP_US, ESC_STOP_US, ESC_STOP_US, ESC_STOP_US);
      }
      return;
    }

    // Safety interlock: refuse to ARM unless throttle is at 0% (<= 1020 us)
    if (!armed) {
      if (reqThr > 1020) {
        Serial.println("WARN: ARM rejected! Lower throttle to 0% before arming.");
        if (hasUdpPeer) {
          udp.beginPacket(peerIp, peerPort);
          udp.print("WARN: ARM rejected! Lower throttle to 0% before arming.\n");
          udp.endPacket();
        }
        return;
      }
      armed = true;
      Serial.println("EVENT: ARMED (Bench Test Cap = 1350 us)");
    }

    motorTarget = (uint8_t)constrain(reqMode, 0, 4);
    cmdThrUs = (uint16_t)constrain(reqThr, ESC_STOP_US, ESC_BENCH_MAX_US);

    uint16_t m[4] = {ESC_STOP_US, ESC_STOP_US, ESC_STOP_US, ESC_STOP_US};
    if (motorTarget == 0) {
      m[0] = m[1] = m[2] = m[3] = cmdThrUs;
    } else {
      m[motorTarget - 1] = cmdThrUs;
    }
    writeEscAll(m[0], m[1], m[2], m[3]);
  }
}

static void pollCommands() {
  // 1. USB Serial input
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (usbLen > 0) {
        usbBuf[usbLen] = '\0';
        handleCommandLine(usbBuf);
        usbLen = 0;
      }
    } else if (usbLen < sizeof(usbBuf) - 1) {
      usbBuf[usbLen++] = c;
    }
  }

  // 2. Wi-Fi UDP input
  int pktLen = udp.parsePacket();
  if (pktLen > 0) {
    peerIp = udp.remoteIP();
    peerPort = udp.remotePort();
    hasUdpPeer = true;
    char ubuf[128];
    int n = udp.read(ubuf, sizeof(ubuf) - 1);
    if (n > 0) {
      ubuf[n] = '\0';
      // Handle newline-delimited UDP payloads
      char *tok = strtok(ubuf, "\r\n");
      while (tok != nullptr) {
        handleCommandLine(tok);
        tok = strtok(nullptr, "\r\n");
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(400);

  escReady = initEsc(); // Lock all 4 ESCs at 1000 us immediately

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000UL);
  Wire.setTimeOut(20);
  delay(40);

  imuReady = imuInit();
  if (imuReady) {
    for (int i = 0; i < 3 && !gyroCalibrated; i++) {
      gyroCalibrated = calibrateGyro();
      if (!gyroCalibrated) delay(600);
    }
  }

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  udp.begin(UDP_PORT);

  Serial.printf("INIT esc=%d imu=%d cal=%d | WiFi AP=%s IP=%s:%u | MAX_BENCH=%u us\n",
                escReady, imuReady, gyroCalibrated, AP_SSID,
                WiFi.softAPIP().toString().c_str(), UDP_PORT, ESC_BENCH_MAX_US);
  lastImuUs = micros();
  lastTlmMs = millis();
}

void loop() {
  pollCommands();

  const uint32_t nowMs = millis();
  if (armed && (nowMs - lastCmdMs > WATCHDOG_MS)) {
    emergencyKill("WATCHDOG: Signal timeout (>450 ms) -> AUTO DISARM");
  }

  // 250 Hz IMU Attitude Update
  const uint32_t nowUs = micros();
  if (imuReady && gyroCalibrated && (uint32_t)(nowUs - lastImuUs) >= 4000) {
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
      const float accRoll = atan2f(bodyAy, sqrtf(bodyAx * bodyAx + bodyAz * bodyAz)) * RAD_TO_DEG;
      const float accPitch = atan2f(-bodyAx, sqrtf(bodyAy * bodyAy + bodyAz * bodyAz)) * RAD_TO_DEG;
      const float rateRoll = gx - gyroBiasRoll;
      const float ratePitch = -gy - gyroBiasPitch;
      rateYaw = gz - gyroBiasYaw;

      if (!attitudeReady) {
        estimateRoll = accRoll;
        estimatePitch = accPitch;
        attitudeReady = true;
      }

      const float alpha = constrain(powf(0.991f, dt / 0.004f), 0.0f, 1.0f);
      estimateRoll = constrain(alpha * (estimateRoll + rateRoll * dt) + (1.0f - alpha) * accRoll, -60.0f, 60.0f);
      estimatePitch = constrain(alpha * (estimatePitch + ratePitch * dt) + (1.0f - alpha) * accPitch, -60.0f, 60.0f);
      rollLevel = estimateRoll - FIXED_LEVEL_ROLL_DEG;
      pitchLevel = estimatePitch - FIXED_LEVEL_PITCH_DEG;
    }
  }

  // 25 Hz Telemetry Broadcast to USB Serial and Wi-Fi UDP Peer
  if (nowMs - lastTlmMs >= 40) {
    lastTlmMs = nowMs;
    char tlm[160];
    snprintf(tlm, sizeof(tlm),
             "TLM,arm=%d,r=%.2f,p=%.2f,yr=%.2f,m1=%u,m2=%u,m3=%u,m4=%u",
             armed ? 1 : 0, rollLevel, pitchLevel, rateYaw,
             escUs[0], escUs[1], escUs[2], escUs[3]);
    Serial.println(tlm);
    if (hasUdpPeer) {
      udp.beginPacket(peerIp, peerPort);
      udp.print(tlm);
      udp.print("\n");
      udp.endPacket();
    }
  }
}
