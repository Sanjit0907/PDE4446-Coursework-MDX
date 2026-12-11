#include <Arduino.h>
#include <Wire.h>

// ============================================================
// TI-RSLK MAX - STAGE 6A: MPU-6050 ORIENTATION AND SIGN TEST
// Arduino Uno
//
// No motors are driven by this sketch. Its only job is to answer four
// questions before the IMU is trusted by the main program:
//
//   1. Is the MPU-6050 talking at all?            (WHO_AM_I)
//   2. Which axis is vertical, and is it up?      (accelerometer)
//      -> that vertical axis is the YAW axis
//   3. Does turning LEFT make the heading RISE?   (sign / GYRO_Z_INVERTED)
//   4. How fast does the heading drift when still? (bias quality)
//
// WIRING (GY-521 breakout)
//   VCC -> 5V      (the breakout has its own 3.3 V regulator)
//   GND -> common ground
//   SDA -> A4
//   SCL -> A5
//   AD0 -> GND, or left unconnected
//
// All THREE gyro axes are integrated and displayed, not just Z. That way, if
// the board turns out to be mounted on its side, the test shows which axis
// is actually measuring yaw instead of just reading zero.
//
// KEEP THE ROBOT COMPLETELY STILL during the calibration at startup.
//
// Serial, 115200 baud:
//   z = zero all three headings
//   b = re-measure the bias (robot must be still)
//   d = 30 second drift test
//   o = orientation report
//   t = guided 90 degree turn test
//   ? = help
// ============================================================

// -------------------- SENSOR SETTINGS -----------------------
uint8_t  mpuAddr   = 0x68;          // 0x69 if AD0 is tied high; both are tried
const float GYRO_SCALE  = 65.5f;    // LSB per deg/s at +/-500 dps
const float ACCEL_SCALE = 16384.0f; // LSB per g at +/-2 g
const int   CAL_SAMPLES = 500;      // about 1.1 s
const float DEADBAND_DPS = 0.30f;   // below this, treat the rate as zero

// -------------------- STATE ---------------------------------
float biasX = 0, biasY = 0, biasZ = 0;
float headX = 0, headY = 0, headZ = 0;      // integrated angles, degrees
float rateX = 0, rateY = 0, rateZ = 0;      // deg/s, bias removed
float accX = 0, accY = 0, accZ = 0;         // g
bool  mpuFound = false;
uint32_t lastUs = 0;
uint32_t lastPrintMs = 0;
const uint32_t PRINT_MS = 200;

// -------------------- I2C HELPERS ---------------------------
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

// Reads `count` bytes starting at `reg` into buf. Returns false on any fault.
bool mpuRead(uint8_t reg, uint8_t count, uint8_t *buf) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(mpuAddr, count, (uint8_t)true);
  for (uint8_t i = 0; i < count; i++) {
    if (Wire.available() < 1) return false;
    buf[i] = Wire.read();
  }
  return true;
}

// Accelerometer X/Y/Z then gyro X/Y/Z, raw counts.
bool readAll(int16_t *a, int16_t *g) {
  uint8_t b[6];
  if (!mpuRead(0x3B, 6, b)) return false;             // ACCEL_XOUT_H
  a[0] = (int16_t)((b[0] << 8) | b[1]);
  a[1] = (int16_t)((b[2] << 8) | b[3]);
  a[2] = (int16_t)((b[4] << 8) | b[5]);
  if (!mpuRead(0x43, 6, b)) return false;             // GYRO_XOUT_H
  g[0] = (int16_t)((b[0] << 8) | b[1]);
  g[1] = (int16_t)((b[2] << 8) | b[3]);
  g[2] = (int16_t)((b[4] << 8) | b[5]);
  return true;
}

// -------------------- SETUP / CALIBRATION -------------------
bool findMpu() {
  const uint8_t tryAddr[2] = {0x68, 0x69};
  uint8_t who;
  for (uint8_t i = 0; i < 2; i++) {
    mpuAddr = tryAddr[i];
    if (!mpuRead(0x75, 1, &who)) continue;            // WHO_AM_I
    if (who == 0x68 || who == 0x70 || who == 0x72 || who == 0x71) {
      Serial.print(F("# found sensor at 0x"));
      Serial.print(mpuAddr, 16);
      Serial.print(F(", WHO_AM_I = 0x"));
      Serial.println(who, 16);
      return true;
    }
  }
  return false;
}

// Measure the resting output of all three gyro axes. The robot MUST be still:
// whatever it is doing now is what gets treated as "not turning".
void measureBias() {
  Serial.print(F("# measuring bias, keep still "));
  long sx = 0, sy = 0, sz = 0;
  int16_t a[3], g[3];
  int good = 0;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    if (readAll(a, g)) {
      sx += g[0]; sy += g[1]; sz += g[2];
      good++;
    }
    if ((i % 100) == 0) Serial.print('.');
    delay(2);
  }
  Serial.println();
  if (good < CAL_SAMPLES / 2) {
    Serial.println(F("# !! too many failed reads - check the wiring"));
    return;
  }
  biasX = (float)sx / good;
  biasY = (float)sy / good;
  biasZ = (float)sz / good;
  Serial.print(F("# bias raw  X ")); Serial.print(biasX, 1);
  Serial.print(F("  Y "));           Serial.print(biasY, 1);
  Serial.print(F("  Z "));           Serial.println(biasZ, 1);
  Serial.print(F("# bias deg/s X ")); Serial.print(biasX / GYRO_SCALE, 2);
  Serial.print(F("  Y "));            Serial.print(biasY / GYRO_SCALE, 2);
  Serial.print(F("  Z "));            Serial.println(biasZ / GYRO_SCALE, 2);
  headX = headY = headZ = 0;
  lastUs = micros();
}

// -------------------- ORIENTATION REPORT --------------------
// Gravity points down, so whichever accelerometer axis reads about +/-1 g is
// the vertical one - and the vertical axis is the one that measures yaw.
void orientationReport() {
  const float ax = fabs(accX), ay = fabs(accY), az = fabs(accZ);
  Serial.println();
  Serial.println(F("# ---- ORIENTATION ----"));
  Serial.print(F("# accel  X ")); Serial.print(accX, 2);
  Serial.print(F(" g   Y "));     Serial.print(accY, 2);
  Serial.print(F(" g   Z "));     Serial.print(accZ, 2);
  Serial.println(F(" g"));

  const float total = sqrt(accX*accX + accY*accY + accZ*accZ);
  Serial.print(F("# total  ")); Serial.print(total, 2);
  Serial.println(F(" g   (should be close to 1.00 when still)"));

  char axis = 'Z';
  float v = accZ;
  if (ax > ay && ax > az)      { axis = 'X'; v = accX; }
  else if (ay > ax && ay > az) { axis = 'Y'; v = accY; }

  Serial.print(F("# vertical axis: "));
  Serial.print(axis);
  Serial.print(F(", reading "));
  Serial.print(v, 2);
  Serial.println(v > 0 ? F(" g  (axis points UP)") : F(" g  (axis points DOWN)"));

  if (axis == 'Z') {
    Serial.println(F("# -> board is FLAT. Yaw is on gyro Z. This is the intended mounting."));
    if (v < 0) {
      Serial.println(F("# -> but Z points DOWN, so the board is upside down."));
      Serial.println(F("#    Yaw still works, the sign is just flipped - see the turn test."));
    }
  } else {
    Serial.print(F("# -> board is mounted ON ITS SIDE. Yaw is on gyro "));
    Serial.print(axis);
    Serial.println(F(", not Z."));
    Serial.println(F("#    Either remount it flat, or tell me and I will change the axis"));
    Serial.println(F("#    the main sketch reads."));
  }
  Serial.println(F("# ---------------------"));
  Serial.println();
}

// -------------------- DRIFT TEST ----------------------------
// How far the heading wanders in 30 s while the robot sits still. This is the
// error that accumulates during a run, so it is the number that matters.
void driftTest() {
  Serial.println();
  Serial.println(F("# ---- 30 s DRIFT TEST: do not touch the robot ----"));
  headX = headY = headZ = 0;
  lastUs = micros();
  const uint32_t t0 = millis();
  uint32_t nextReport = 0;

  while (millis() - t0 < 30000UL) {
    int16_t a[3], g[3];
    if (readAll(a, g)) {
      const uint32_t nowUs = micros();
      float dt = (nowUs - lastUs) * 1e-6f;
      lastUs = nowUs;
      if (dt > 0 && dt < 0.1f) {
        float rx = (g[0] - biasX) / GYRO_SCALE;
        float ry = (g[1] - biasY) / GYRO_SCALE;
        float rz = (g[2] - biasZ) / GYRO_SCALE;
        if (fabs(rx) < DEADBAND_DPS) rx = 0;
        if (fabs(ry) < DEADBAND_DPS) ry = 0;
        if (fabs(rz) < DEADBAND_DPS) rz = 0;
        headX += rx * dt; headY += ry * dt; headZ += rz * dt;
      }
    }
    const uint32_t el = millis() - t0;
    if (el >= nextReport) {
      nextReport += 5000;
      Serial.print(F("#   t=")); Serial.print(el / 1000);
      Serial.print(F("s  X ")); Serial.print(headX, 2);
      Serial.print(F("  Y "));  Serial.print(headY, 2);
      Serial.print(F("  Z "));  Serial.println(headZ, 2);
    }
    if (Serial.available()) { Serial.read(); Serial.println(F("# aborted")); return; }
  }

  Serial.print(F("# drift over 30 s:  Z = ")); Serial.print(headZ, 2);
  Serial.print(F(" deg  ->  "));               Serial.print(headZ * 2.0f, 1);
  Serial.println(F(" deg/min"));
  if (fabs(headZ) < 1.0f)      Serial.println(F("# GOOD - under 1 deg in 30 s."));
  else if (fabs(headZ) < 3.0f) Serial.println(F("# ACCEPTABLE - the stop-time re-zeroing will handle this."));
  else {
    Serial.println(F("# TOO MUCH. Press 'b' to re-measure the bias, and check that"));
    Serial.println(F("# the sensor is screwed down and nothing is vibrating."));
  }
  Serial.println();
}

// -------------------- GUIDED TURN TEST ----------------------
void turnTest() {
  Serial.println();
  Serial.println(F("# ---- 90 DEGREE TURN TEST ----"));
  Serial.println(F("# 1. Put the robot flat on the desk, pointing straight ahead."));
  Serial.println(F("# 2. Headings zeroed now."));
  Serial.println(F("# 3. Turn the WHOLE ROBOT 90 degrees to the LEFT"));
  Serial.println(F("#    (anti-clockwise seen from above), then stop."));
  Serial.println(F("# 4. Read HZ below and compare:"));
  Serial.println(F("#      about +90  ->  GYRO_Z_INVERTED = false   (leave as is)"));
  Serial.println(F("#      about -90  ->  GYRO_Z_INVERTED = true    (change it)"));
  Serial.println(F("#      about 0    ->  wrong axis, run 'o' for the orientation report"));
  Serial.println(F("# ------------------------------"));
  headX = headY = headZ = 0;
  lastUs = micros();
}

// -------------------- HELP ----------------------------------
void printHelp() {
  Serial.println(F("# z = zero headings | b = re-measure bias | d = 30 s drift test"));
  Serial.println(F("# o = orientation report | t = guided 90 deg turn test | ? = help"));
  Serial.println(F("# live line: AX AY AZ in g, GX GY GZ in deg/s, HX HY HZ in degrees"));
}

// -------------------- SETUP ---------------------------------
void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);
  delay(100);

  Serial.println();
  Serial.println(F("# TI-RSLK MAX - stage 6A, MPU-6050 orientation and sign test"));
  Serial.println(F("# no motors are driven by this sketch"));

  mpuFound = findMpu();
  if (!mpuFound) {
    Serial.println(F("# !! NO SENSOR FOUND at 0x68 or 0x69"));
    Serial.println(F("#    check: VCC->5V, GND->common ground, SDA->A4, SCL->A5"));
    Serial.println(F("#    a missing common ground is the usual cause"));
    return;
  }

  mpuWrite(0x6B, 0x00);   // wake up
  mpuWrite(0x1B, 0x08);   // gyro +/-500 dps
  mpuWrite(0x1C, 0x00);   // accel +/-2 g
  mpuWrite(0x1A, 0x03);   // DLPF ~44 Hz
  delay(100);

  measureBias();

  // One accel sample so the first orientation report has real numbers.
  int16_t a[3], g[3];
  if (readAll(a, g)) {
    accX = a[0] / ACCEL_SCALE;
    accY = a[1] / ACCEL_SCALE;
    accZ = a[2] / ACCEL_SCALE;
  }
  orientationReport();
  printHelp();
  Serial.println(F("# press 't' for the turn test - that is the one that settles the sign"));
}

// -------------------- LOOP ----------------------------------
void loop() {
  if (!mpuFound) { delay(500); return; }

  while (Serial.available()) {
    const char c = Serial.read();
    switch (c) {
      case 'z': case 'Z':
        headX = headY = headZ = 0; lastUs = micros();
        Serial.println(F("# headings zeroed"));
        break;
      case 'b': case 'B': measureBias();      break;
      case 'd': case 'D': driftTest();        break;
      case 'o': case 'O': orientationReport();break;
      case 't': case 'T': turnTest();         break;
      case '?': printHelp();                  break;
      default: break;
    }
  }

  int16_t a[3], g[3];
  if (readAll(a, g)) {
    const uint32_t nowUs = micros();
    float dt = (nowUs - lastUs) * 1e-6f;
    lastUs = nowUs;

    accX = a[0] / ACCEL_SCALE;
    accY = a[1] / ACCEL_SCALE;
    accZ = a[2] / ACCEL_SCALE;

    rateX = (g[0] - biasX) / GYRO_SCALE;
    rateY = (g[1] - biasY) / GYRO_SCALE;
    rateZ = (g[2] - biasZ) / GYRO_SCALE;

    // Dead-band, so sensor noise does not integrate into a steady drift.
    if (fabs(rateX) < DEADBAND_DPS) rateX = 0;
    if (fabs(rateY) < DEADBAND_DPS) rateY = 0;
    if (fabs(rateZ) < DEADBAND_DPS) rateZ = 0;

    if (dt > 0 && dt < 0.1f) {
      headX += rateX * dt;
      headY += rateY * dt;
      headZ += rateZ * dt;
    }
  }

  const uint32_t now = millis();
  if (now - lastPrintMs >= PRINT_MS) {
    lastPrintMs = now;
    Serial.print(F("AX ")); Serial.print(accX, 2);
    Serial.print(F(" AY ")); Serial.print(accY, 2);
    Serial.print(F(" AZ ")); Serial.print(accZ, 2);
    Serial.print(F(" | GX ")); Serial.print(rateX, 1);
    Serial.print(F(" GY ")); Serial.print(rateY, 1);
    Serial.print(F(" GZ ")); Serial.print(rateZ, 1);
    Serial.print(F(" | HX ")); Serial.print(headX, 1);
    Serial.print(F(" HY ")); Serial.print(headY, 1);
    Serial.print(F(" HZ ")); Serial.println(headZ, 1);
  }
}
