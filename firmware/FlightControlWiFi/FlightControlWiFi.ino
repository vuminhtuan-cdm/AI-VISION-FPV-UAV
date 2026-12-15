// FlightControlWiFi: Dual-Loop 250Hz PID Flight Controller over Wi-Fi UDP / USB
// Target: Classic ESP32 (Arduino-ESP32 3.x)
// Derived from FlightControl.ino (V29.3) with Virtual RC over Wi-Fi SoftAP (UAV-FPV-CTRL),
// per-motor trim compensation, level trim, and live PID tuning from tools/flight_gcs.py.
//
// SAFETY RULES FOR 3m x 3m x 3m CAGE TESTING:
//   1. Always verify M1..M4 spin directions (CW/CCW) and propeller orientation before arming.
//   2. 450 ms Wi-Fi/USB watchdog auto-disarms and sets all ESCs to 1000 us.
//   3. Auto-disarm crash cutoff if Roll or Pitch exceeds +/- 45 deg while armed.

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
#include <string.h>

#if !defined(CONFIG_IDF_TARGET_ESP32)
#error This build targets classic ESP32
#endif

// ==================== HARDWARE PINOUT ====================
static constexpr uint8_t ESC_PINS[4] = {27, 26, 25, 33}; // M1 FR, M2 RR, M3 RL, M4 FL
static constexpr uint8_t PIN_I2C_SDA = 21;
static constexpr uint8_t PIN_I2C_SCL = 22;
static constexpr uint32_t I2C_CLOCK_HZ = 400000UL;
static constexpr uint8_t MPU6050_ADDR = 0x68;
static constexpr uint8_t GYRO_DLPF = 0x03; // 44Hz hardware DLPF

// ==================== Wi-Fi SoftAP ====================
static constexpr char AP_SSID[] = "UAV-FPV-CTRL";
static constexpr char AP_PASS[] = "12345678";
static constexpr uint16_t UDP_PORT = 4210;

// ==================== ESC & SAFETY LIMITS ====================
static constexpr uint16_t ESC_STOP_US = 1000;
static constexpr uint16_t ESC_ABS_MAX_US = 1850;
static constexpr uint16_t ESC_DEFAULT_CAP_US = 1600; // Safe indoor cage default cap
static constexpr uint16_t PID_I_ENABLE_US = 1120;
static constexpr uint32_t WATCHDOG_MS = 450;
static constexpr float CRASH_ANGLE_DEG = 45.0f;

// Per-motor minimum start thresholds (us) from FlightControl.ino
static constexpr float MOTOR_MIN_US[4] = {1020.0f, 1015.0f, 1020.0f, 1015.0f};

// ==================== IMU CALIBRATION ====================
static constexpr float ACC_OFFSET_COUNTS[3] = {176.6980f, -71.8041f, 481.4220f};
static constexpr float ACC_G_PER_COUNT[3] = {0.000244304f, 0.000248632f, 0.000244596f};
static constexpr float FIXED_LEVEL_ROLL_DEG = 0.1f;
static constexpr float FIXED_LEVEL_PITCH_DEG = 0.15f;

// ==================== DEFAULT PID GAINS (V29.3) ====================
struct PidGains {
  float rateRpP = 0.625f, rateRpI = 2.1f, rateRpD = 0.0088f;
  float rateYawP = 4.0f, rateYawI = 3.3f, rateYawD = 0.0f;
  float angleP = 2.2f, angleI = 0.5f, angleD = 0.007f;
  float levelTrimRoll = 0.0f, levelTrimPitch = 0.0f;
  float motorTrimUs[4] = {0.0f, 0.0f, 0.0f, 0.0f}; // Individual M1..M4 trim (-60..+60 us)
  float yawMixSign = -1.0f;
  uint16_t escCapUs = ESC_DEFAULT_CAP_US;
};

static constexpr float MAX_PID_OUTPUT = 400.0f;
static constexpr float MAX_ANGLE_I = 30.0f;
static constexpr float MAX_TILT_CMD_DEG = 10.0f; // Gentle +/- 10 deg cap for 3m cage
static constexpr float MAX_YAW_RATE_DPS = 45.0f;

struct ControlCmd {
  bool reqArm = false;
  uint8_t mode = 5; // 0=Bench ALL, 1..4=Bench M1..M4, 5=PID Flight Mode
  uint16_t thrUs = ESC_STOP_US;
  float rollDeg = 0.0f;
  float pitchDeg = 0.0f;
  float yawDps = 0.0f;
  uint32_t lastRxMs = 0;
};

struct PidAxis {
  float integral = 0.0f;
  float previousError = 0.0f;
  float previousMeasured = 0.0f;
  float filteredD = 0.0f;
  bool measurementReady = false;
};

static WiFiUDP udp;
static IPAddress peerIp;
static uint16_t peerPort = 0;
static bool hasUdpPeer = false;

static portMUX_TYPE sharedMux = portMUX_INITIALIZER_UNLOCKED;
static ControlCmd sharedCmd;
static PidGains sharedGains;

// Telemetry snapshot updated by Core 1 Flight Task
static volatile bool tlmArmed = false;
static volatile float tlmRoll = 0.0f, tlmPitch = 0.0f, tlmRateYaw = 0.0f;
static volatile uint16_t tlmEscUs[4] = {ESC_STOP_US, ESC_STOP_US, ESC_STOP_US, ESC_STOP_US};
static volatile uint32_t lateTicks = 0;

// Flight task private state (Core 1)
static bool escReady = false, imuReady = false, gyroCalibrated = false;
static float gyroBiasRoll = 0.0f, gyroBiasPitch = 0.0f, gyroBiasYaw = 0.0f;
static float estimateRoll = 0.0f, estimatePitch = 0.0f;
static bool attitudeReady = false;
static float angleIntegralRoll = 0.0f, angleIntegralPitch = 0.0f;
static float prevAngleErrorRoll = 0.0f, prevAngleErrorPitch = 0.0f;
static bool rpSaturatedPrev = false, yawSaturatedPrev = false;
static PidAxis rollPid, pitchPid, yawPid;
static uint32_t lastPidUs = 0;

static char usbBuf[160];
static size_t usbLen = 0;

static void resetPidIntegrators() {
  rollPid = PidAxis{};
  pitchPid = PidAxis{};
  yawPid = PidAxis{};
  angleIntegralRoll = angleIntegralPitch = 0.0f;
  prevAngleErrorRoll = prevAngleErrorPitch = 0.0f;
  rpSaturatedPrev = yawSaturatedPrev = false;
}

static uint32_t escPulseToDuty(uint16_t us) {
  return ((uint64_t)us * 16384ULL) / 2000ULL;
}

static void writeEscOutputs(bool allow, const float m[4], uint16_t capUs) {
  for (int i = 0; i < 4; i++) {
    uint16_t us = (allow && isfinite(m[i]))
                      ? (uint16_t)roundf(constrain(m[i], (float)ESC_STOP_US, (float)capUs))
                      : ESC_STOP_US;
    tlmEscUs[i] = us;
    if (escReady) {
      ledcWrite(ESC_PINS[i], escPulseToDuty(us));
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
  for (uint8_t i = 0; i < 8; i++) {
    if (i2cRead(MPU6050_ADDR, 0x75, &who, 1) && who == 0x68 &&
        i2cWrite(MPU6050_ADDR, 0x6B, 0x00) &&
        i2cWrite(MPU6050_ADDR, 0x1A, GYRO_DLPF) &&
        i2cWrite(MPU6050_ADDR, 0x1B, 0x08) &&
        i2cWrite(MPU6050_ADDR, 0x1C, 0x10)) {
      delay(100);
      return true;
    }
    delay(150);
  }
  return false;
}

static bool calibrateGyroDynamic() {
  Serial.println("GYRO CALIBRATION: keep drone still...");
  delay(800);
  const int samples = 500;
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
  if (valid < 450) return false;
  const double mx = sx / valid, my = sy / valid, mz = sz / valid;
  const double stdx = sqrt(fmax(0.0, sxx / valid - mx * mx));
  const double stdy = sqrt(fmax(0.0, syy / valid - my * my));
  const double stdz = sqrt(fmax(0.0, szz / valid - mz * mz));
  if (stdx > 1.5 || stdy > 1.5 || stdz > 1.5 || fabs(mx) > 15 || fabs(my) > 15 || fabs(mz) > 15) {
    return false;
  }
  gyroBiasRoll = (float)mx;
  gyroBiasPitch = (float)my;
  gyroBiasYaw = (float)mz;
  Serial.printf("GYRO CAL OK: Roll %.4f, Pitch %.4f, Yaw %.4f deg/s\n",
                gyroBiasRoll, gyroBiasPitch, gyroBiasYaw);
  return true;
}

static float antiWindupI(float oldI, float proposedI, float error, bool saturated, float dt) {
  if (!saturated) return proposedI;
  if (fabsf(proposedI) < fabsf(oldI)) return proposedI;
  if (oldI * error > 0.0f) return oldI * (1.0f - constrain(dt, 0.0f, 0.02f));
  return oldI;
}

static float ratePidStep(PidAxis &a, float target, float measured, float kp, float ki, float kd,
                         float dt, bool limited, bool iEnabled) {
  const float e = target - measured;
  const float rc = 1.0f / (2.0f * PI * 30.0f);
  const float d = (a.measurementReady && kd != 0.0f) ? -kd * (measured - a.previousMeasured) / dt : 0.0f;
  a.previousMeasured = measured;
  a.measurementReady = true;
  a.filteredD += (dt / (rc + dt)) * (d - a.filteredD);
  const float nextI = constrain(a.integral + ki * (e + a.previousError) * 0.5f * dt, -MAX_PID_OUTPUT, MAX_PID_OUTPUT);
  const float hypothetical = kp * e + nextI + a.filteredD;
  const bool winding = (hypothetical > MAX_PID_OUTPUT && e > 0) || (hypothetical < -MAX_PID_OUTPUT && e < 0);
  if (iEnabled) a.integral = antiWindupI(a.integral, nextI, e, limited || winding, dt);
  a.previousError = e;
  return constrain(kp * e + a.integral + a.filteredD, -MAX_PID_OUTPUT, MAX_PID_OUTPUT);
}

static void broadcastLog(const char *msg) {
  Serial.println(msg);
  if (hasUdpPeer) {
    udp.beginPacket(peerIp, peerPort);
    udp.print(msg);
    udp.print("\n");
    udp.endPacket();
  }
}

static void flightTask(void *) {
  TickType_t wake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(4); // 250 Hz deterministic loop
  bool armed = false;

  for (;;) {
    ControlCmd cmd;
    PidGains g;
    portENTER_CRITICAL(&sharedMux);
    cmd = sharedCmd;
    g = sharedGains;
    portEXIT_CRITICAL(&sharedMux);

    const uint32_t nowMs = millis();
    const bool linkAlive = (cmd.lastRxMs != 0) && ((nowMs - cmd.lastRxMs) <= WATCHDOG_MS);

    const uint32_t nowUs = micros();
    const float dt = lastPidUs ? (uint32_t)(nowUs - lastPidUs) * 1e-6f : 0.004f;
    lastPidUs = nowUs;

    uint8_t b[14];
    const bool imuOk = imuReady && gyroCalibrated && i2cRead(MPU6050_ADDR, 0x3B, b, 14);
    float rollLvl = 0.0f, pitchLvl = 0.0f, rateRoll = 0.0f, ratePitch = 0.0f, rateYaw = 0.0f;

    if (imuOk && dt > 0.0f && dt <= 0.05f) {
      auto val = [&](int i) -> int16_t { return (int16_t)(((uint16_t)b[i] << 8) | b[i + 1]); };
      const float ax = ((float)val(0) - ACC_OFFSET_COUNTS[0]) * ACC_G_PER_COUNT[0];
      const float ay = ((float)val(2) - ACC_OFFSET_COUNTS[1]) * ACC_G_PER_COUNT[1];
      const float az = ((float)val(4) - ACC_OFFSET_COUNTS[2]) * ACC_G_PER_COUNT[2];
      const float gx = val(8) / 65.5f, gy = val(10) / 65.5f, gz = val(12) / 65.5f;

      const float bodyAx = -ax, bodyAy = ay, bodyAz = az;
      const float accRoll = atan2f(bodyAy, sqrtf(bodyAx * bodyAx + bodyAz * bodyAz)) * RAD_TO_DEG;
      const float accPitch = atan2f(-bodyAx, sqrtf(bodyAy * bodyAy + bodyAz * bodyAz)) * RAD_TO_DEG;
      rateRoll = gx - gyroBiasRoll;
      ratePitch = -gy - gyroBiasPitch;
      rateYaw = gz - gyroBiasYaw;

      if (!attitudeReady) {
        estimateRoll = accRoll;
        estimatePitch = accPitch;
        attitudeReady = true;
      }

      const float alpha = constrain(powf(0.991f, dt / 0.004f), 0.0f, 1.0f);
      estimateRoll = constrain(alpha * (estimateRoll + rateRoll * dt) + (1.0f - alpha) * accRoll, -60.0f, 60.0f);
      estimatePitch = constrain(alpha * (estimatePitch + ratePitch * dt) + (1.0f - alpha) * accPitch, -60.0f, 60.0f);

      rollLvl = estimateRoll - FIXED_LEVEL_ROLL_DEG - g.levelTrimRoll;
      pitchLvl = estimatePitch - FIXED_LEVEL_PITCH_DEG - g.levelTrimPitch;
    } else {
      resetPidIntegrators();
      attitudeReady = false;
    }

    // Arm / Disarm state machine with safety interlocks
    if (!linkAlive || !imuOk || !cmd.reqArm) {
      if (armed) {
        armed = false;
        resetPidIntegrators();
      }
    } else if (!armed) {
      // Pre-arm check: throttle must be idle AND frame relatively level (< 8 deg)
      if (cmd.thrUs <= 1020 && fabsf(rollLvl) < 8.0f && fabsf(pitchLvl) < 8.0f) {
        armed = true;
        resetPidIntegrators();
      }
    } else if (cmd.mode == 5 && (fabsf(rollLvl) > CRASH_ANGLE_DEG || fabsf(pitchLvl) > CRASH_ANGLE_DEG)) {
      // Crash protection cutoff inside indoor cage
      armed = false;
      resetPidIntegrators();
      portENTER_CRITICAL(&sharedMux);
      sharedCmd.reqArm = false;
      portEXIT_CRITICAL(&sharedMux);
    }

    float motor[4] = {(float)ESC_STOP_US, (float)ESC_STOP_US, (float)ESC_STOP_US, (float)ESC_STOP_US};
    const bool thrActive = cmd.thrUs >= 1040;
    const bool allowEsc = armed && linkAlive && imuOk && thrActive;

    if (allowEsc) {
      if (cmd.mode == 5) {
        // ===== CASCADED DUAL-LOOP PID FLIGHT MODE =====
        const bool iEnabled = (cmd.thrUs >= PID_I_ENABLE_US);
        if (!iEnabled) resetPidIntegrators();

        const float rollErr = cmd.rollDeg - rollLvl;
        const float pitchErr = cmd.pitchDeg - pitchLvl;

        if (iEnabled) {
          const float nextR = constrain(angleIntegralRoll + g.angleI * (rollErr + prevAngleErrorRoll) * 0.5f * dt, -MAX_ANGLE_I, MAX_ANGLE_I);
          const float nextP = constrain(angleIntegralPitch + g.angleI * (pitchErr + prevAngleErrorPitch) * 0.5f * dt, -MAX_ANGLE_I, MAX_ANGLE_I);
          angleIntegralRoll = antiWindupI(angleIntegralRoll, nextR, rollErr, rpSaturatedPrev, dt);
          angleIntegralPitch = antiWindupI(angleIntegralPitch, nextP, pitchErr, rpSaturatedPrev, dt);
        }

        const float rollRateTgt = constrain(g.angleP * rollErr + angleIntegralRoll - g.angleD * rateRoll, -250.0f, 250.0f);
        const float pitchRateTgt = constrain(g.angleP * pitchErr + angleIntegralPitch - g.angleD * ratePitch, -250.0f, 250.0f);
        prevAngleErrorRoll = rollErr;
        prevAngleErrorPitch = pitchErr;

        const float rOut = ratePidStep(rollPid, rollRateTgt, rateRoll, g.rateRpP, g.rateRpI, g.rateRpD, dt, rpSaturatedPrev, iEnabled);
        const float pOut = ratePidStep(pitchPid, pitchRateTgt, ratePitch, g.rateRpP, g.rateRpI, g.rateRpD, dt, rpSaturatedPrev, iEnabled);
        const float yOut = ratePidStep(yawPid, cmd.yawDps, rateYaw, g.rateYawP, g.rateYawI, g.rateYawD, dt, yawSaturatedPrev, iEnabled);

        const float yawMix = yOut * g.yawMixSign;
        const float mix[4] = {
            -rOut + pOut + yawMix, // M1 FR
            -rOut - pOut - yawMix, // M2 RR
             rOut - pOut + yawMix, // M3 RL
             rOut + pOut - yawMix  // M4 FL
        };

        bool clipping = false;
        for (int k = 0; k < 4; k++) {
          const float desired = (float)cmd.thrUs + g.motorTrimUs[k] + mix[k];
          motor[k] = constrain(desired, MOTOR_MIN_US[k], (float)g.escCapUs);
          if (fabsf(motor[k] - desired) > 0.01f) clipping = true;
        }
        rpSaturatedPrev = clipping && (fabsf(rOut) + fabsf(pOut) > 1e-5f);
        yawSaturatedPrev = clipping && (fabsf(yOut) > 1e-5f);
      } else {
        // ===== BENCH TEST MODE (0=ALL, 1..4=SINGLE MOTOR, CAPPED AT 1350 us) =====
        const uint16_t benchUs = constrain(cmd.thrUs, ESC_STOP_US, (uint16_t)1350);
        if (cmd.mode == 0) {
          for (int k = 0; k < 4; k++) motor[k] = (float)benchUs + g.motorTrimUs[k];
        } else if (cmd.mode >= 1 && cmd.mode <= 4) {
          motor[cmd.mode - 1] = (float)benchUs + g.motorTrimUs[cmd.mode - 1];
        }
        resetPidIntegrators();
      }
    } else {
      resetPidIntegrators();
    }

    const uint16_t activeCap = (cmd.mode == 5) ? g.escCapUs : 1350;
    writeEscOutputs(allowEsc, motor, activeCap);

    tlmArmed = armed;
    tlmRoll = rollLvl;
    tlmPitch = pitchLvl;
    tlmRateYaw = rateYaw;

    if (xTaskGetTickCount() - wake > period) lateTicks++;
    vTaskDelayUntil(&wake, period);
  }
}

static void handleCommandLine(const char *line) {
  if (strncmp(line, "KILL", 4) == 0) {
    portENTER_CRITICAL(&sharedMux);
    sharedCmd.reqArm = false;
    sharedCmd.thrUs = ESC_STOP_US;
    portEXIT_CRITICAL(&sharedMux);
    broadcastLog("EVENT: EMERGENCY KILL -> MOTORS LOCKED");
    return;
  }

  // CMD,<arm>,<mode>,<thr_us>,<roll_pct>,<pitch_pct>,<yaw_pct>
  int reqArm = 0, mode = 5, thr = ESC_STOP_US, rPct = 0, pPct = 0, yPct = 0;
  if (sscanf(line, "CMD,%d,%d,%d,%d,%d,%d", &reqArm, &mode, &thr, &rPct, &pPct, &yPct) >= 3) {
    portENTER_CRITICAL(&sharedMux);
    sharedCmd.lastRxMs = millis();
    sharedCmd.mode = (uint8_t)constrain(mode, 0, 5);
    sharedCmd.thrUs = (uint16_t)constrain(thr, ESC_STOP_US, sharedGains.escCapUs);
    sharedCmd.rollDeg = constrain((float)rPct * 0.01f * MAX_TILT_CMD_DEG, -MAX_TILT_CMD_DEG, MAX_TILT_CMD_DEG);
    sharedCmd.pitchDeg = constrain((float)pPct * 0.01f * MAX_TILT_CMD_DEG, -MAX_TILT_CMD_DEG, MAX_TILT_CMD_DEG);
    sharedCmd.yawDps = constrain((float)yPct * 0.01f * MAX_YAW_RATE_DPS, -MAX_YAW_RATE_DPS, MAX_YAW_RATE_DPS);
    sharedCmd.reqArm = (reqArm != 0);
    portEXIT_CRITICAL(&sharedMux);
    return;
  }

  // TRIM,<m1_us>,<m2_us>,<m3_us>,<m4_us>,<lvl_roll_deg>,<lvl_pitch_deg>,<cap_us>,<yaw_sign>
  float m1 = 0, m2 = 0, m3 = 0, m4 = 0, lr = 0, lp = 0;
  int capUs = ESC_DEFAULT_CAP_US, ySign = -1;
  if (sscanf(line, "TRIM,%f,%f,%f,%f,%f,%f,%d,%d", &m1, &m2, &m3, &m4, &lr, &lp, &capUs, &ySign) == 8) {
    portENTER_CRITICAL(&sharedMux);
    sharedGains.motorTrimUs[0] = constrain(m1, -80.0f, 80.0f);
    sharedGains.motorTrimUs[1] = constrain(m2, -80.0f, 80.0f);
    sharedGains.motorTrimUs[2] = constrain(m3, -80.0f, 80.0f);
    sharedGains.motorTrimUs[3] = constrain(m4, -80.0f, 80.0f);
    sharedGains.levelTrimRoll = constrain(lr, -10.0f, 10.0f);
    sharedGains.levelTrimPitch = constrain(lp, -10.0f, 10.0f);
    sharedGains.escCapUs = (uint16_t)constrain(capUs, 1200, ESC_ABS_MAX_US);
    sharedGains.yawMixSign = (ySign >= 0) ? 1.0f : -1.0f;
    portEXIT_CRITICAL(&sharedMux);
    broadcastLog("CFG: Updated motor trims, level trim & ESC cap.");
    return;
  }

  // PID,<rateP>,<rateI>,<rateD>,<angleP>,<angleI>,<yawP>,<yawI>
  float rp = 0, ri = 0, rd = 0, ap = 0, ai = 0, yp = 0, yi = 0;
  if (sscanf(line, "PID,%f,%f,%f,%f,%f,%f,%f", &rp, &ri, &rd, &ap, &ai, &yp, &yi) == 7) {
    portENTER_CRITICAL(&sharedMux);
    sharedGains.rateRpP = constrain(rp, 0.0f, 3.0f);
    sharedGains.rateRpI = constrain(ri, 0.0f, 10.0f);
    sharedGains.rateRpD = constrain(rd, 0.0f, 0.05f);
    sharedGains.angleP = constrain(ap, 0.0f, 8.0f);
    sharedGains.angleI = constrain(ai, 0.0f, 3.0f);
    sharedGains.rateYawP = constrain(yp, 0.0f, 10.0f);
    sharedGains.rateYawI = constrain(yi, 0.0f, 10.0f);
    portEXIT_CRITICAL(&sharedMux);
    broadcastLog("CFG: Updated PID gains.");
  }
}

static void pollCommands() {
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

  int pktLen = udp.parsePacket();
  if (pktLen > 0) {
    peerIp = udp.remoteIP();
    peerPort = udp.remotePort();
    hasUdpPeer = true;
    char ubuf[160];
    int n = udp.read(ubuf, sizeof(ubuf) - 1);
    if (n > 0) {
      ubuf[n] = '\0';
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
  delay(350);

  escReady = initEsc();
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(20);
  delay(40);

  imuReady = imuInit();
  if (imuReady) {
    for (int i = 0; i < 3 && !gyroCalibrated; i++) {
      gyroCalibrated = calibrateGyroDynamic();
      if (!gyroCalibrated) delay(800);
    }
  }

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  udp.begin(UDP_PORT);

  Serial.printf("INIT esc=%d imu=%d cal=%d | AP=%s IP=%s:%u | PID 250Hz Core1\n",
                escReady, imuReady, gyroCalibrated, AP_SSID,
                WiFi.softAPIP().toString().c_str(), UDP_PORT);

  if (escReady && imuReady && gyroCalibrated) {
    xTaskCreatePinnedToCore(flightTask, "FlightPID", 6144, nullptr, 3, nullptr, 1);
  } else {
    Serial.println("ERROR: Init failed, motors locked!");
  }
}

void loop() {
  pollCommands();

  static uint32_t lastTlmMs = 0;
  const uint32_t nowMs = millis();
  if (nowMs - lastTlmMs >= 40) { // 25 Hz telemetry back to GCS
    lastTlmMs = nowMs;
    char tlm[160];
    snprintf(tlm, sizeof(tlm),
             "TLM,arm=%d,r=%.2f,p=%.2f,yr=%.2f,m1=%u,m2=%u,m3=%u,m4=%u",
             tlmArmed ? 1 : 0, tlmRoll, tlmPitch, tlmRateYaw,
             tlmEscUs[0], tlmEscUs[1], tlmEscUs[2], tlmEscUs[3]);
    Serial.println(tlm);
    if (hasUdpPeer) {
      udp.beginPacket(peerIp, peerPort);
      udp.print(tlm);
      udp.print("\n");
      udp.endPacket();
    }
  }
  delay(2);
}
