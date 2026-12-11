#include <Arduino.h>
#include <Wire.h>

// ============================================================
// PDE4446 MOTION CONTROL - COURSEWORK 1
// TI-RSLK MAX chassis + Arduino Uno + HC-SR04 + 3 mode LEDs
//
// Sanjit Sriprasanna (M01142490) and Havinesh Kumar (M01152797)
// Middlesex University Dubai
//
// ------------------------------------------------------------
// WHAT THIS DOES - the six required behaviours
//   1. Drives in a straight line along the route.
//   2. Stops three times at evenly spaced points along the route.
//   3. Waits 1 second at each stop, then resumes.
//   4. Detects an obstacle, REDUCES SPEED, then drives around it.
//   5. Returns to the original line and to normal speed afterwards.
//   6. Shows the current operating mode on three LEDs.
//
// ------------------------------------------------------------
// TWO HEADING SOURCES, EACH USED WHERE IT IS ACTUALLY BETTER
//
// STRAIGHT LINE  -> ENCODERS.     heading = (distR - distL) / TRACK_WIDTH
//   "Drive straight" means "turn both wheels equally", which is exactly what
//   this measures. It CANNOT DRIFT: equal counts means zero error, however
//   long the run. A gyro integrates a rate, so any bias error grows without
//   limit over a 30 second run - which is the wrong trade for a straight line.
//
// BYPASS CURVE   -> GYRO (MPU-6050).
//   Here the robot is deliberately turning, so the wheels are meant to run at
//   different rates and the encoder heading becomes a calculation that leans
//   entirely on TRACK_WIDTH being exact, and on neither wheel slipping while
//   it scrubs round a curve. The gyro measures the rotation that actually
//   happened. For a smooth arc, where the sideways offset is the integral of
//   the heading, that accuracy is what makes the manoeuvre repeatable.
//
// THE KEY DETAIL: the gyro heading is RE-ZEROED at the instant each bypass
// begins. It is therefore only ever integrated for the five seconds or so
// that the manoeuvre lasts, never across the whole run - so bias drift, the
// gyro's one real weakness, has no time to matter. Its strength is kept and
// its weakness designed out.
//
// The gyro's RATE output is also used for the damping (D) term even when
// driving straight. A measured rate is far cleaner than differentiating the
// encoder heading, and since it is never integrated there it cannot drift.
//
// If the MPU-6050 does not answer at boot, everything still runs: the bypass
// falls back to encoder heading and the robot says so.
//
// ------------------------------------------------------------
// CONTROL STRUCTURE - two nested loops
//
//   encoders -> distance each wheel
//                 |
//                 +--> route distance = (L + R) / 2
//                 +--> heading        = (R - L) / TRACK_WIDTH
//                                          |
//                          0 - heading ----+   heading error
//                                          |
//                                   PD controller
//                                          |
//                              wheel speed DIFFERENCE
//                                          |
//                     +--------------------+--------------------+
//                     v                                         v
//            left target speed                        right target speed
//                     |                                         |
//               per-wheel PI                              per-wheel PI
//                     |                                         |
//                   PWM_L                                     PWM_R
//
// The INNER loop makes each wheel reach a commanded speed in mm/s, measured
// from its own encoder. That is what absorbs one motor being weaker than the
// other. The OUTER loop holds a direction and converts heading error into a
// speed difference between the wheels.
//
// Serial: w = start | x = stop | + / - = speed | r = reset | p = telemetry
// ============================================================


// -------------------- PINS ----------------------------------
const uint8_t PIN_PWM_L   = 5;
const uint8_t PIN_DIR_L   = 13;
const uint8_t PIN_PWM_R   = 6;
const uint8_t PIN_DIR_R   = 8;
const uint8_t PIN_SLEEP_L = 10;
const uint8_t PIN_SLEEP_R = 11;

const uint8_t PIN_ENC_L_A = 2;    // must be an interrupt pin
const uint8_t PIN_ENC_L_B = 4;
const uint8_t PIN_ENC_R_A = 3;    // must be an interrupt pin
const uint8_t PIN_ENC_R_B = 12;

const uint8_t TRIG_PIN = 9;
const uint8_t ECHO_PIN = 7;

const uint8_t PIN_LED_DRIVE = A0;   // green
const uint8_t PIN_LED_STOP  = A1;   // red
const uint8_t PIN_LED_AVOID = A2;   // yellow

// Set these false/true to match how the robot is actually wired.
const bool LEFT_MOTOR_INVERTED  = false;
const bool RIGHT_MOTOR_INVERTED = false;
const bool LEFT_ENC_INVERTED    = true;
const bool RIGHT_ENC_INVERTED   = true;


// ############################################################
// ##          T U N I N G   B L O C K  -  EDIT HERE         ##
// ############################################################

// == 1. ROUTE ================================================
const float ROUTE_LENGTH_MM = 3620.0f;  // total distance to travel (max 362 cm)

// == 2. SPEED ================================================
float       CRUISE_SPEED = 150.0f;  // mm/s  normal driving
const float SLOW_SPEED   =  70.0f;  // mm/s  reduced speed near the obstacle
const float AVOID_SPEED  =  90.0f;  // mm/s  during the bypass

// == 3. THE THREE STOPS ======================================
// The brief says "stop three times every three seconds", but the rubric
// marks "three reasonably evenly distributed locations". On a 4.4 m route
// at 150 mm/s, stopping every 3 s of driving puts all three stops in the
// first 1.4 m - not evenly distributed. So this stops at evenly spaced
// DISTANCES by default, which is what the rubric rewards.
// Set STOPS_BY_DISTANCE = false for the literal every-3-seconds reading.
const bool     STOPS_BY_DISTANCE = true;
const uint8_t  TOTAL_STOPS       = 3;
const uint32_t STOP_DURATION_MS  = 1000;   // wait 1 s at each stop
const uint32_t DRIVE_SEGMENT_MS  = 3000;   // only used if STOPS_BY_DISTANCE false

// == 4. OBSTACLE DETECTION ===================================
// Distances from the face of the sensor, in cm.
// Keep AVOID_DIST_CM at 30 or below: a low HC-SR04 angled even slightly
// downwards reads the FLOOR at roughly 40-70 cm, and a trigger set up
// there fires the bypass on a floor echo.
const float SLOW_DIST_CM     = 50.0f;   // start reducing speed here
const float AVOID_DIST_CM    = 25.0f;   // commit to the bypass here
const float SAFETY_STOP_CM   = 12.0f;   // too close - stop dead
const uint32_t PING_INTERVAL_MS = 60;

// Consecutive pings that must agree before committing to a bypass.
// One bad echo should never be able to send the robot off the line.
const uint8_t CONFIRM_PINGS  = 3;
// No bypass within this distance of the start, where the sensor has not
// settled and anything near the start line would trigger it.
const float   ARM_AFTER_MM   = 250.0f;

// == 5. OBSTACLE AND ROBOT SIZE ==============================
// Coursework cone: 130 x 130 x 165 mm.  Tissue box: 100 x 100 x 120 mm.
const float OBSTACLE_WIDTH_MM   = 130.0f;
const float OBSTACLE_DEPTH_MM   = 130.0f;
const float ROBOT_HALF_WIDTH_MM =  75.0f;
const float SENSOR_TO_REAR_MM   = 160.0f;
const float CLEARANCE_MM        =  60.0f;

// == 6. BYPASS SHAPE - A SMOOTH S-CURVE ======================
// No pivots and no stopping: the robot leans out, runs past, leans back.
// Each leg ends on a MEASURED position, never on a timer or a counted turn.
//
//   SIDE_STEP_MM >= ROBOT_HALF_WIDTH + OBSTACLE_WIDTH/2 + CLEARANCE
//                 = 75 + 65 + 60 = 200 mm
const float SIDE_STEP_MM = 200.0f;

// How hard it leans while crossing. Bigger gets across in less forward
// distance but needs more room to straighten up again. 45 deg is a good
// balance: the forward distance used equals the sideways distance gained.
const float CURVE_ANGLE_DEG = 45.0f;
const float RAMP_MM         = 80.0f;   // distance over which the lean blends in
const float NEAR_LINE_MM    = 40.0f;   // counts as "back on the line"
const float REALIGN_DEG     = 8.0f;    // and heading within this of straight
                                       // (the residual is carried over and
                                       //  steered out, so this can be loose)

// ALONG_MM is derived in setup() so the robot's REAR is past the obstacle's
// rear before it leans back in. setup() prints what it chose. Override here.
const float ALONG_MM_MANUAL = 0.0f;

const uint32_t PHASE_TIMEOUT_MS = 8000;   // safety net per phase
const float    LEG_MAX_MM       = 900.0f; // and a distance cap per leg

// == 6b. IMU =================================================
const uint8_t MPU_ADDR          = 0x68;
const float   GYRO_SCALE        = 65.5f;  // LSB per deg/s at +/-500 dps
const bool    GYRO_Z_INVERTED   = false;  // flip if heading falls turning left
const float   GYRO_DEADBAND_DPS = 0.30f;  // stops noise integrating into drift
const int     GYRO_CAL_SAMPLES  = 500;    // ~1.1 s at boot, robot must be still

// If the gyro and encoder headings disagree by more than this during a
// bypass, something is wrong with one of them - fall back to the encoders
// and say so, rather than steering on a number that may be nonsense.
const float HEADING_DISAGREE_DEG = 25.0f;

// == 7. CALIBRATION ==========================================
const float WHEEL_DIAMETER_MM = 70.0f;
const float COUNTS_PER_REV    = 607.0f;  // verified: 1 m push read 1008 mm
const float TRACK_WIDTH_MM    = 148.0f;  // from the 90 deg pivot test

// == 8. CONTROL GAINS ========================================
// Per-wheel speed loop.
const float KP = 0.20f;
const float KI = 0.50f;
const float INTEGRAL_LIMIT = 60.0f;

// Feedforward: the PWM a wheel needs before any correction.
//   pwm = FF_OFFSET + FF_SLOPE * target_speed
const float FF_OFFSET = 8.0f;
const float FF_SLOPE  = 0.31f;

const int PWM_MIN = 0;
const int PWM_MAX = 150;    // 150/255 of ~8.4 V is about 4.9 V, the motor rating

// Heading loop (PD). Output is a wheel-speed difference in mm/s.
//   robot weaves          -> KP_HEAD down, or KD_HEAD up
//   drifts and never returns -> KP_HEAD up
const float KP_HEAD = 4.0f;    // mm/s of difference per degree of error
const float KD_HEAD = 0.8f;    // damping, per deg/s
const float MAX_HEAD_DIFF = 70.0f;

// If the heading ever gets this far off during normal driving, something
// physical has happened. Stop rather than drive on across the room.
const float MAX_HEADING_OFF_DEG = 45.0f;

// == 9. STARTUP ==============================================
const uint32_t AUTOSTART_MS = 7000;   // 0 = wait for 'w'
const uint32_t CONTROL_INTERVAL_MS   = 50;    // 20 Hz
const uint32_t TELEMETRY_INTERVAL_MS = 200;

// ############################################################
// ##            E N D   O F   T U N I N G   B L O C K       ##
// ############################################################


// -------------------- DERIVED -------------------------------
const float MM_PER_TICK = (PI * WHEEL_DIAMETER_MM) / COUNTS_PER_REV;
const float DEG_PER_RAD = 57.29578f;
float alongMm = 0.0f;          // worked out in setup()

// -------------------- ENCODERS ------------------------------
volatile long ticksL = 0;
volatile long ticksR = 0;

void isrLeft() {
  const int d = (digitalRead(PIN_ENC_L_A) != digitalRead(PIN_ENC_L_B)) ? 1 : -1;
  ticksL += LEFT_ENC_INVERTED ? -d : d;
}
void isrRight() {
  const int d = (digitalRead(PIN_ENC_R_A) != digitalRead(PIN_ENC_R_B)) ? 1 : -1;
  ticksR += RIGHT_ENC_INVERTED ? -d : d;
}
long readTicks(volatile long &t) {
  noInterrupts();
  const long v = t;
  interrupts();
  return v;
}

// -------------------- STATE ---------------------------------
// Plain constants, not an enum: the Arduino IDE generates function
// prototypes ABOVE the file's type definitions, so an enum named in a
// function signature fails to compile.
const uint8_t ST_IDLE  = 0;
const uint8_t ST_DRIVE = 1;   // normal straight-line driving
const uint8_t ST_STOP  = 2;   // one of the three scheduled stops
const uint8_t ST_SLOW  = 3;   // obstacle seen, speed reduced
const uint8_t ST_AVOID = 4;   // driving around the obstacle
const uint8_t ST_DONE  = 5;   // route complete
const uint8_t ST_FAULT = 6;   // stopped by a safety guard

uint8_t  robotState   = ST_IDLE;
uint32_t stateStartMs = 0;

// Bypass phases - one smooth S-curve, no pivots, no stopping
const uint8_t AV_CURVE_OUT  = 0;  // lean right, until clear of the obstacle
const uint8_t AV_ALONG      = 1;  // straight again, running past it
const uint8_t AV_CURVE_BACK = 2;  // lean left, back toward the line
const uint8_t AV_REALIGN    = 3;  // settle onto the line and straighten up
const uint8_t AV_FINISHED   = 4;

uint8_t  avPhase = AV_CURVE_OUT;
float    phaseStartDist = 0.0f;
float    phaseStartHead = 0.0f;
uint32_t phaseStartMs = 0;

// Odometry
// odometerMm is TOTAL path length - used to measure each bypass leg.
// progressMm is travel projected onto the ORIGINAL route direction - used for
// the stops and for deciding the route is finished. They differ by the
// sideways part of the bypass, which is not forward progress.
float odometerMm = 0.0f;
float progressMm = 0.0f;

// TWO independent heading estimates, always both maintained so they can be
// compared. headingDeg is whichever one is currently being steered on.
float headingEnc  = 0.0f;   // from the wheel difference - cannot drift
// Added to the raw encoder heading. Used once, at the end of a bypass, to
// hand the TRUE residual heading error back to the straight-line loop.
float headingEncBias = 0.0f;
float headingGyro = 0.0f;   // from the MPU, re-zeroed at each bypass
float headingDeg  = 0.0f;   // the one in use right now
float prevHeadingEnc = 0.0f;
float headingRate = 0.0f;   // deg/s, from the gyro when it is available
float headingTarget = 0.0f;

// Position within a bypass, integrated from the active heading.
float bypassFwdMm = 0.0f;   // forward, along the route direction
float bypassLatMm = 0.0f;   // sideways; NEGATIVE is right of the line
bool  usingGyro = false;    // true while steering on the gyro

// IMU
float    gyroZOffset = 0.0f;
bool     gyroOk = false;
uint32_t lastGyroUs = 0;

// Wheel control
float integralL = 0.0f, integralR = 0.0f;
float velocityL = 0.0f, velocityR = 0.0f;
long  prevTicksL = 0, prevTicksR = 0;
int   pwmL = 0, pwmR = 0;

// Stops
uint8_t  stopsDone = 0;
float    nextStopAtMm = 0.0f;
uint32_t segmentStartMs = 0;

// Obstacle
float    obstacleCm = 999.0f;
float    usBuf[3] = {999.0f, 999.0f, 999.0f};
uint8_t  usIndex = 0;
uint8_t  confirmCount = 0;
bool     safetyStop = false;
uint32_t lastPingMs = 0;

// Housekeeping
uint32_t lastControlMs = 0, lastTelemetryMs = 0, armedAtMs = 0;
bool     autoStartArmed = (AUTOSTART_MS > 0);
bool     telemetryOn = true;


// -------------------- IMU -----------------------------------
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

int16_t readGyroZRaw() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);                       // GYRO_ZOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)2, (uint8_t)true);
  if (Wire.available() < 2) return 0;
  const uint8_t hi = Wire.read();
  const uint8_t lo = Wire.read();
  return (int16_t)(((uint16_t)hi << 8) | lo);
}

float measureGyroBias(int samples) {
  long sum = 0;
  for (int i = 0; i < samples; i++) { sum += readGyroZRaw(); delay(2); }
  return (float)sum / (float)samples;
}

bool initIMU() {
  Wire.begin();
  Wire.setClock(400000);

  // WHO_AM_I first: confirm the chip is really there before trusting it.
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(MPU_ADDR, (uint8_t)1, (uint8_t)true);
  if (Wire.available() < 1) return false;
  const uint8_t who = Wire.read();
  if (who != 0x68 && who != 0x70 && who != 0x72) return false;  // 6050/6500/9250

  if (!mpuWrite(0x6B, 0x00)) return false;   // wake
  if (!mpuWrite(0x1B, 0x08)) return false;   // +/-500 dps
  if (!mpuWrite(0x1A, 0x03)) return false;   // DLPF ~44 Hz
  delay(100);

  gyroZOffset = measureGyroBias(GYRO_CAL_SAMPLES);
  lastGyroUs = micros();
  return true;
}

// Integrate the gyro. Called every control step so the estimate is always
// live, whether or not it is currently the one being steered on.
void updateGyro() {
  if (!gyroOk) return;

  const uint32_t nowUs = micros();
  float dt = (nowUs - lastGyroUs) * 1e-6f;
  lastGyroUs = nowUs;
  if (dt <= 0.0f || dt > 0.1f) return;      // stalled or absurd interval

  float r = (readGyroZRaw() - gyroZOffset) / GYRO_SCALE;
  if (GYRO_Z_INVERTED) r = -r;
  if (fabs(r) < GYRO_DEADBAND_DPS) r = 0.0f;

  headingRate  = r;                          // used for damping in both modes
  headingGyro += r * dt;
}

// Re-zero the gyro heading. Called at the start of every bypass, which is
// what keeps bias drift irrelevant: it is only ever integrated across one
// manoeuvre, never across the whole run.
void zeroGyroHeading() {
  headingGyro = 0.0f;
  lastGyroUs = micros();
}

// ============================================================
// LOW LEVEL
// ============================================================
void driveMotor(uint8_t pwmPin, uint8_t dirPin, bool inverted, int value) {
  bool forward = (value >= 0);
  if (inverted) forward = !forward;
  digitalWrite(dirPin, forward ? HIGH : LOW);
  analogWrite(pwmPin, constrain(abs(value), 0, 255));
}

void stopMotors() {
  analogWrite(PIN_PWM_L, 0);
  analogWrite(PIN_PWM_R, 0);
  pwmL = 0; pwmR = 0;
}

// Per-wheel PI with feedforward and conditional-integration anti-windup.
// SIGNED throughout: a negative target means that wheel runs backwards, which
// is what the pivots need. driveMotor() turns the sign into a direction pin.
int wheelPI(float target, float measured, float &integral, float dt) {
  if (fabs(target) < 1.0f) { integral = 0.0f; return 0; }

  const float error = target - measured;
  const float cand  = constrain(integral + KI * error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  const float sign  = (target >= 0.0f) ? 1.0f : -1.0f;
  const float ff    = sign * (FF_OFFSET + FF_SLOPE * fabs(target));
  const float out   = ff + KP * error + cand;
  const float lim   = constrain(out, -(float)PWM_MAX, (float)PWM_MAX);

  // Integrate only when not saturated, or when the error would bring the
  // output back out of saturation.
  if (out == lim || (out > PWM_MAX && error < 0) || (out < -PWM_MAX && error > 0)) {
    integral = cand;
  }
  return (int)lim;
}

void resetWheelControl() {
  integralL = 0.0f; integralR = 0.0f;
  velocityL = 0.0f; velocityR = 0.0f;
  prevTicksL = readTicks(ticksL);
  prevTicksR = readTicks(ticksR);
  stopMotors();
}

void resetOdometry() {
  odometerMm = 0.0f; progressMm = 0.0f;
  headingEnc = 0.0f; headingGyro = 0.0f; headingDeg = 0.0f; headingEncBias = 0.0f;
  prevHeadingEnc = 0.0f; headingRate = 0.0f;
  bypassFwdMm = 0.0f; bypassLatMm = 0.0f;
  if (gyroOk) zeroGyroHeading();
  headingTarget = 0.0f;
  ticksL = 0; ticksR = 0;
  prevTicksL = 0; prevTicksR = 0;
}

// Distance along the route and heading, both from the wheel counts alone.
void updateOdometry() {
  const float dL = readTicks(ticksL) * MM_PER_TICK;
  const float dR = readTicks(ticksR) * MM_PER_TICK;

  const float total = (dL + dR) * 0.5f;
  const float step  = total - odometerMm;
  odometerMm = total;

  // Encoder heading: always maintained, cannot drift.
  headingEnc = ((dR - dL) / TRACK_WIDTH_MM) * DEG_PER_RAD + headingEncBias;

  // Pick which estimate to steer on. The gyro is used only inside a bypass,
  // where it is accurate and has just been re-zeroed; the encoders are used
  // everywhere else, where they cannot drift.
  usingGyro  = (robotState == ST_AVOID) && gyroOk;
  headingDeg = usingGyro ? headingGyro : headingEnc;

  // Damping term: prefer the gyro's measured rate, which is far cleaner than
  // differentiating a heading. Never integrated here, so it cannot drift.
  if (!gyroOk) {
    headingRate = (headingEnc - prevHeadingEnc) / 0.05f;
  }
  prevHeadingEnc = headingEnc;

  // Only travel along the ORIGINAL route direction counts as progress, so
  // the sideways part of a bypass does not eat into the route length.
  progressMm += step * cos(headingDeg / DEG_PER_RAD);

  // Position within the bypass, integrated from the active heading.
  if (robotState == ST_AVOID) {
    bypassFwdMm += step * cos(headingDeg / DEG_PER_RAD);
    bypassLatMm += step * sin(headingDeg / DEG_PER_RAD);
  }
}

// ============================================================
// STRAIGHT-LINE DRIVING
// ============================================================
// PD on heading error produces a speed DIFFERENCE between the wheels; the
// two PI loops then actually deliver those speeds.
void driveStraight(float speed, float dt) {
  const float err = headingTarget - headingDeg;
  float corr = KP_HEAD * err - KD_HEAD * headingRate;
  corr = constrain(corr, -MAX_HEAD_DIFF, MAX_HEAD_DIFF);

  const float tL = speed - corr;
  const float tR = speed + corr;

  pwmL = wheelPI(tL, velocityL, integralL, dt);
  pwmR = wheelPI(tR, velocityR, integralR, dt);
  driveMotor(PIN_PWM_L, PIN_DIR_L, LEFT_MOTOR_INVERTED, pwmL);
  driveMotor(PIN_PWM_R, PIN_DIR_R, RIGHT_MOTOR_INVERTED, pwmR);
}

// Blend a heading target in over the first RAMP_MM of a leg, so the robot
// eases into the lean instead of snapping to it. This is what makes the
// path a smooth S rather than a sequence of corners.
float rampedTarget(float finalDeg, float legDistMm) {
  if (RAMP_MM <= 0.0f) return finalDeg;
  const float f = constrain(legDistMm / RAMP_MM, 0.0f, 1.0f);
  return finalDeg * f;
}

// ============================================================
// ULTRASONIC - median of three, so one bad echo cannot decide anything
// ============================================================
float pingOnce() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  const unsigned long us = pulseIn(ECHO_PIN, HIGH, 12000UL);  // ~2 m ceiling
  if (us == 0) return 999.0f;                                  // nothing in range
  return us / 58.0f;
}

float medianOf3(float a, float b, float c) {
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

void updateSensor(uint32_t now) {
  if (now - lastPingMs < PING_INTERVAL_MS) return;
  lastPingMs = now;
  usBuf[usIndex] = pingOnce();
  usIndex = (usIndex + 1) % 3;
  obstacleCm = medianOf3(usBuf[0], usBuf[1], usBuf[2]);
}

// Speed reduced in proportion to how close the obstacle is: full speed
// beyond SLOW_DIST_CM, down to SLOW_SPEED at the trigger distance.
float speedForObstacle() {
  if (obstacleCm >= SLOW_DIST_CM) return CRUISE_SPEED;
  if (obstacleCm <= AVOID_DIST_CM) return SLOW_SPEED;
  const float f = (obstacleCm - AVOID_DIST_CM) / (SLOW_DIST_CM - AVOID_DIST_CM);
  return SLOW_SPEED + f * (CRUISE_SPEED - SLOW_SPEED);
}

// ============================================================
// MODE LEDS
// ============================================================
void updateLeds(uint32_t now) {
  bool g = false, r = false, y = false;

  if      (robotState == ST_DRIVE) { g = true; }
  else if (robotState == ST_STOP)  { r = true; }
  else if (robotState == ST_SLOW)  { g = true; y = true; }
  else if (robotState == ST_AVOID) { y = true; }
  else if (robotState == ST_FAULT) { r = ((now / 150) % 2) == 0; }
  else if (robotState == ST_DONE)  { g = r = y = ((now / 600) % 2) == 0; }
  else {
    // Idle: green blinks, and blinks fast over the last 2 s of the countdown.
    uint32_t period = 500;
    if (autoStartArmed) {
      const uint32_t waited = now - armedAtMs;
      if (waited < AUTOSTART_MS && (AUTOSTART_MS - waited) <= 2000) period = 125;
    }
    g = ((now / period) % 2) == 0;
  }
  if (safetyStop) r = true;

  digitalWrite(PIN_LED_DRIVE, g ? HIGH : LOW);
  digitalWrite(PIN_LED_STOP,  r ? HIGH : LOW);
  digitalWrite(PIN_LED_AVOID, y ? HIGH : LOW);
}

// ============================================================
// RUN CONTROL
// ============================================================
void setState(uint8_t s, uint32_t now) {
  robotState = s;
  stateStartMs = now;
}

void scheduleNextStop() {
  // Evenly spaced: on a 4400 mm route with 3 stops, at 1100, 2200, 3300.
  if (STOPS_BY_DISTANCE) {
    nextStopAtMm = ROUTE_LENGTH_MM * (float)(stopsDone + 1) / (float)(TOTAL_STOPS + 1);
  }
}

void startRun(uint32_t now) {
  stopMotors();
  resetWheelControl();
  resetOdometry();
  stopsDone = 0;
  confirmCount = 0;
  safetyStop = false;
  for (uint8_t i = 0; i < 3; i++) usBuf[i] = 999.0f;
  obstacleCm = 999.0f;
  scheduleNextStop();
  segmentStartMs = now;
  autoStartArmed = false;
  setState(ST_DRIVE, now);

  Serial.println(F("# RUN STARTED"));
  Serial.print(F("# route ")); Serial.print(ROUTE_LENGTH_MM, 0);
  Serial.print(F(" mm, ")); Serial.print(TOTAL_STOPS);
  Serial.print(F(" stops, 1 s each, cruise "));
  Serial.print(CRUISE_SPEED, 0); Serial.println(F(" mm/s"));
}

void abortRun() {
  stopMotors();
  resetWheelControl();
  confirmCount = 0;
  safetyStop = false;
  autoStartArmed = false;
  robotState = ST_IDLE;
  Serial.println(F("# stopped"));
}

void beginBypass(uint32_t now) {
  Serial.print(F("# OBSTACLE confirmed at "));
  Serial.print(obstacleCm, 1);
  Serial.print(F(" cm, route "));
  Serial.print(progressMm, 0);
  Serial.println(F(" mm - starting bypass"));

  avPhase = AV_CURVE_OUT;
  phaseStartDist = odometerMm;
  phaseStartMs = now;
  confirmCount = 0;
  bypassFwdMm = 0.0f;
  bypassLatMm = 0.0f;
  headingTarget = 0.0f;
  phaseStartHead = headingEnc;    // baseline for the gyro-vs-encoder check

  // RE-ZERO THE GYRO HERE. From this instant it is integrated for only the
  // few seconds the manoeuvre lasts, so bias drift has no time to matter.
  // Whatever it had accumulated over the run so far is discarded.
  if (gyroOk) {
    zeroGyroHeading();
    Serial.println(F("# steering on the GYRO for this manoeuvre"));
  } else {
    Serial.println(F("# no IMU - steering the bypass on encoder heading"));
  }

  resetWheelControl();
  setState(ST_AVOID, now);
}

void nextPhase(uint32_t now) {
  avPhase++;
  phaseStartDist = odometerMm;
  phaseStartMs = now;
  // NOTE: the wheel PI state is deliberately NOT reset between legs. The
  // robot never stops during the S-curve, so clearing the integrators would
  // put a speed dip at every leg boundary and make the path visibly lumpy.
}

// One pivot or one straight leg per phase, each ending on a measured value.
void updateBypass(uint32_t now, float dt) {
  // Every phase has a timeout, so a stalled wheel cannot hang the run.
  if (now - phaseStartMs > PHASE_TIMEOUT_MS) {
    Serial.print(F("# !! bypass phase "));
    Serial.print(avPhase);
    Serial.println(F(" timed out - stopping"));
    stopMotors();
    setState(ST_FAULT, now);
    return;
  }

  // Cross-check the two heading sources. They should agree closely; if they
  // do not, one of them is wrong and steering on the gyro is no longer safe.
  if (usingGyro && fabs(headingGyro - (headingEnc - phaseStartHead)) > HEADING_DISAGREE_DEG) {
    Serial.print(F("# !! gyro "));
    Serial.print(headingGyro, 1);
    Serial.print(F(" vs encoder "));
    Serial.print(headingEnc - phaseStartHead, 1);
    Serial.println(F(" deg - disagree, falling back to encoders"));
    gyroOk = false;                      // encoder heading from here on
  }

  const float legMm = fabs(odometerMm - phaseStartDist);
  if (legMm > LEG_MAX_MM) {
    Serial.print(F("# !! bypass leg ")); Serial.print(avPhase);
    Serial.println(F(" ran too far - stopping"));
    stopMotors(); setState(ST_FAULT, now); return;
  }

  switch (avPhase) {
    case AV_CURVE_OUT:
      // Lean right, easing the target in over RAMP_MM. Ends on MEASURED
      // sideways offset, not on an angle turned or a distance counted.
      headingTarget = rampedTarget(-CURVE_ANGLE_DEG, legMm);
      driveStraight(AVOID_SPEED, dt);
      if (bypassLatMm <= -(SIDE_STEP_MM - 20.0f)) {
        headingTarget = 0.0f;
        nextPhase(now);
        Serial.print(F("# clear of the line by "));
        Serial.print(-bypassLatMm, 0); Serial.println(F(" mm - running past"));
      }
      break;

    case AV_ALONG:
      // Straight again, parallel to the route, until the robot's rear is
      // past the obstacle's rear.
      headingTarget = 0.0f;
      driveStraight(AVOID_SPEED, dt);
      if (bypassFwdMm >= alongMm) {
        nextPhase(now);
        Serial.println(F("# past the obstacle - leaning back in"));
      }
      break;

    case AV_CURVE_BACK: {
      // Lean left to return, EASING THE LEAN OUT as the line approaches.
      // A fixed lean held until the last moment makes the robot arrive at the
      // line still pointing across it, overshoot, and have to come back. This
      // way it settles onto the line instead of crossing it.
      const float remaining = -bypassLatMm;                  // mm still to go
      const float f = constrain(remaining / (SIDE_STEP_MM * 0.8f), 0.0f, 1.0f);
      headingTarget = rampedTarget(+CURVE_ANGLE_DEG, legMm) * f;
      driveStraight(AVOID_SPEED, dt);
      if (bypassLatMm >= -NEAR_LINE_MM) {
        headingTarget = 0.0f;
        nextPhase(now);
      }
      break;
    }

    case AV_REALIGN:
      // Steer out the last of the offset and straighten up. A small lean
      // proportional to how far off the line the robot still is.
      headingTarget = constrain(-bypassLatMm * 0.08f, -12.0f, 12.0f);
      driveStraight(AVOID_SPEED, dt);
      if (fabs(bypassLatMm) < NEAR_LINE_MM && fabs(headingDeg) < REALIGN_DEG) {
        nextPhase(now);
      }
      break;

    default:
      Serial.print(F("# bypass complete - lateral error "));
      Serial.print(bypassLatMm, 0);
      Serial.println(F(" mm, back to normal speed"));
      headingTarget = 0.0f;

      // Hand steering back to the encoders, CARRYING THE RESIDUAL HEADING
      // ERROR ACROSS. Zeroing it here would tell the straight-line loop that
      // whatever direction the robot happens to be pointing is now "straight",
      // and a few degrees left uncorrected becomes a couple of hundred mm of
      // drift over the rest of the route. The gyro was zeroed to the route
      // direction when the bypass began, so its reading now IS that error.
      {
        const float residual = gyroOk ? headingGyro
                                      : (headingEnc - phaseStartHead);
        const float rawEnc = headingEnc - headingEncBias;
        headingEncBias = residual - rawEnc;   // so headingEnc now reads residual
        prevHeadingEnc = residual;
        Serial.print(F("# residual heading "));
        Serial.print(residual, 1);
        Serial.println(F(" deg - straight-line loop will steer it out"));
      }
      resetWheelControl();
      segmentStartMs = now;
      setState(ST_DRIVE, now);
      break;
  }
}

// ============================================================
// MAIN CONTROL STEP
// ============================================================
void controlStep(uint32_t now, float dt) {
  // --- measure ---
  const long l = readTicks(ticksL), r = readTicks(ticksR);
  velocityL = ((l - prevTicksL) * MM_PER_TICK) / dt;
  velocityR = ((r - prevTicksR) * MM_PER_TICK) / dt;
  prevTicksL = l; prevTicksR = r;

  updateGyro();        // keep the gyro estimate live in every state
  updateOdometry();    // encoder heading, progress, and which one is in use

  // --- close-range safety stop, active in every moving state ---
  if (obstacleCm <= SAFETY_STOP_CM && robotState != ST_IDLE && robotState != ST_DONE) {
    if (!safetyStop) {
      safetyStop = true;
      Serial.print(F("# SAFETY STOP - something at "));
      Serial.print(obstacleCm, 1); Serial.println(F(" cm"));
    }
    stopMotors();
    return;
  } else if (safetyStop && obstacleCm > SAFETY_STOP_CM + 5.0f) {
    safetyStop = false;
    Serial.println(F("# clear - resuming"));
    resetWheelControl();
  }
  if (safetyStop) { stopMotors(); return; }

  // --- the bypass runs its own phase machine ---
  if (robotState == ST_AVOID) { updateBypass(now, dt); return; }

  if (robotState == ST_IDLE || robotState == ST_DONE || robotState == ST_FAULT) {
    stopMotors();
    return;
  }

  // --- route finished? ---
  if (progressMm >= ROUTE_LENGTH_MM) {
    stopMotors();
    setState(ST_DONE, now);
    Serial.print(F("# ROUTE COMPLETE - "));
    Serial.print(progressMm, 0);
    Serial.print(F(" mm, final heading "));
    Serial.print(headingDeg, 1);
    Serial.println(F(" deg"));
    return;
  }

  // --- the three scheduled stops ---
  if (robotState == ST_STOP) {
    stopMotors();
    if (now - stateStartMs >= STOP_DURATION_MS) {
      stopsDone++;
      scheduleNextStop();
      segmentStartMs = now;
      resetWheelControl();
      setState(ST_DRIVE, now);
      Serial.print(F("# resuming after stop ")); Serial.println(stopsDone);
    }
    return;
  }

  // Time to stop?
  if (stopsDone < TOTAL_STOPS) {
    const bool due = STOPS_BY_DISTANCE ? (progressMm >= nextStopAtMm)
                                       : (now - segmentStartMs >= DRIVE_SEGMENT_MS);
    if (due) {
      stopMotors();
      resetWheelControl();
      setState(ST_STOP, now);
      Serial.print(F("# STOP ")); Serial.print(stopsDone + 1);
      Serial.print(F(" of ")); Serial.print(TOTAL_STOPS);
      Serial.print(F(" at ")); Serial.print(progressMm, 0);
      Serial.println(F(" mm - waiting 1 s"));
      return;
    }
  }

  // --- runaway guard ---
  if (fabs(headingDeg - headingTarget) > MAX_HEADING_OFF_DEG) {
    stopMotors();
    setState(ST_FAULT, now);
    Serial.print(F("# !! heading "));
    Serial.print(headingDeg, 1);
    Serial.println(F(" deg off course - stopped. Check for a stalled wheel."));
    return;
  }

  // --- obstacle: confirm over several pings before committing ---
  if (obstacleCm <= AVOID_DIST_CM) {
    if (confirmCount < 255) confirmCount++;
  } else {
    confirmCount = 0;
  }

  if (confirmCount >= CONFIRM_PINGS) {
    if (progressMm >= ARM_AFTER_MM) {
      beginBypass(now);
      return;
    } else {
      Serial.print(F("# !! reading "));
      Serial.print(obstacleCm, 1);
      Serial.print(F(" cm at only "));
      Serial.print(progressMm, 0);
      Serial.println(F(" mm - IGNORED. Check the sensor is not aimed at the floor."));
      confirmCount = 0;
    }
  }

  // --- normal driving, with the speed reduced near an obstacle ---
  const float speed = speedForObstacle();
  const uint8_t want = (speed < CRUISE_SPEED - 1.0f) ? ST_SLOW : ST_DRIVE;
  if (want != robotState) {
    setState(want, now);
    if (want == ST_SLOW) {
      Serial.print(F("# obstacle ahead at "));
      Serial.print(obstacleCm, 1);
      Serial.print(F(" cm - slowing to "));
      Serial.print(speed, 0); Serial.println(F(" mm/s"));
    } else {
      Serial.println(F("# path clear - back to normal speed"));
    }
  }
  driveStraight(speed, dt);
}

// ============================================================
// TELEMETRY AND SERIAL
// ============================================================
void sendTelemetry() {
  Serial.print(F("STATE,"));   Serial.print(robotState);
  Serial.print(F(",ROUTE,"));  Serial.print(progressMm, 0);
  Serial.print(F(",HEAD,"));   Serial.print(headingDeg, 1);
  Serial.print(F(",SRC,"));    Serial.print(usingGyro ? F("GYR") : F("ENC"));
  Serial.print(F(",HEAD_E,")); Serial.print(headingEnc, 1);
  Serial.print(F(",HEAD_G,")); Serial.print(headingGyro, 1);
  Serial.print(F(",LAT,"));    Serial.print(bypassLatMm, 0);
  Serial.print(F(",DIST_CM,"));Serial.print(obstacleCm, 1);
  Serial.print(F(",VL,"));     Serial.print(velocityL, 0);
  Serial.print(F(",VR,"));     Serial.print(velocityR, 0);
  Serial.print(F(",PWM_L,"));  Serial.print(pwmL);
  Serial.print(F(",PWM_R,"));  Serial.print(pwmR);
  Serial.print(F(",STOPS,"));  Serial.println(stopsDone);
}

void handleSerial(uint32_t now) {
  while (Serial.available()) {
    const char c = Serial.read();
    switch (c) {
      case 'w': case 'W':
        if (robotState == ST_IDLE || robotState == ST_DONE || robotState == ST_FAULT) startRun(now);
        break;
      case 'x': case 'X': abortRun(); break;
      case 'r': case 'R':
        resetOdometry(); resetWheelControl();
        Serial.println(F("# odometry reset"));
        break;
      case '+': case '=':
        CRUISE_SPEED = min(260.0f, CRUISE_SPEED + 10.0f);
        Serial.print(F("# cruise ")); Serial.println(CRUISE_SPEED, 0);
        break;
      case '-': case '_':
        CRUISE_SPEED = max(40.0f, CRUISE_SPEED - 10.0f);
        Serial.print(F("# cruise ")); Serial.println(CRUISE_SPEED, 0);
        break;
      case 'p': case 'P': telemetryOn = !telemetryOn; break;
      default: break;
    }
  }
}

// ============================================================
void setup() {
  pinMode(PIN_PWM_L, OUTPUT); pinMode(PIN_DIR_L, OUTPUT);
  pinMode(PIN_PWM_R, OUTPUT); pinMode(PIN_DIR_R, OUTPUT);
  pinMode(PIN_SLEEP_L, OUTPUT); pinMode(PIN_SLEEP_R, OUTPUT);
  analogWrite(PIN_PWM_L, 0); analogWrite(PIN_PWM_R, 0);
  digitalWrite(PIN_SLEEP_L, HIGH); digitalWrite(PIN_SLEEP_R, HIGH);

  pinMode(PIN_LED_DRIVE, OUTPUT);
  pinMode(PIN_LED_STOP,  OUTPUT);
  pinMode(PIN_LED_AVOID, OUTPUT);

  // Never enable the internal pull-ups here: the encoders output 3.3 V into
  // a 5 V Uno and only clear the HIGH threshold by about 0.3 V as it is.
  pinMode(PIN_ENC_L_A, INPUT); pinMode(PIN_ENC_L_B, INPUT);
  pinMode(PIN_ENC_R_A, INPUT); pinMode(PIN_ENC_R_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrLeft,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrRight, CHANGE);

  pinMode(TRIG_PIN, OUTPUT); pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // All three LEDs on means "calibrating - do not touch me". A nudge during
  // this spoils the bias, which is the one thing that can make the gyro lie.
  digitalWrite(PIN_LED_DRIVE, HIGH);
  digitalWrite(PIN_LED_STOP,  HIGH);
  digitalWrite(PIN_LED_AVOID, HIGH);
  Serial.begin(115200);
  Serial.println(F("# calibrating gyro - KEEP THE ROBOT PERFECTLY STILL"));
  gyroOk = initIMU();

  // Forward travel from the moment of detection, by which point the robot's
  // REAR must be past the obstacle's rear. Measured from the bypass start, so
  // it includes the forward distance used up by the lean-out curve.
  if (ALONG_MM_MANUAL > 0.0f) {
    alongMm = ALONG_MM_MANUAL;
  } else {
    alongMm = AVOID_DIST_CM * 10.0f + OBSTACLE_DEPTH_MM + SENSOR_TO_REAR_MM;
  }

  const uint32_t now = millis();
  lastControlMs = now; lastTelemetryMs = now; lastPingMs = now;
  armedAtMs = now;
  resetWheelControl();
  resetOdometry();

  Serial.println();
  Serial.println(F("# PDE4446 Motion Control Coursework 1"));
  if (gyroOk) {
    Serial.print(F("# MPU-6050 OK, bias ")); Serial.println(gyroZOffset, 1);
    Serial.println(F("# straight line -> ENCODER heading | bypass curve -> GYRO"));
    Serial.println(F("# CHECK: turn the robot LEFT by hand, HEAD_G must RISE."));
    Serial.println(F("#        if it falls, set GYRO_Z_INVERTED = true"));
  } else {
    Serial.println(F("# !! MPU-6050 NOT FOUND - check SDA A4, SCL A5, VCC, GND"));
    Serial.println(F("# running on ENCODER heading only - the bypass still works"));
  }
  Serial.print(F("# route ")); Serial.print(ROUTE_LENGTH_MM, 0);
  Serial.print(F(" mm | cruise ")); Serial.print(CRUISE_SPEED, 0);
  Serial.println(F(" mm/s"));
  Serial.print(F("# stops: ")); Serial.print(TOTAL_STOPS);
  if (STOPS_BY_DISTANCE) {
    Serial.print(F(" evenly spaced at "));
    for (uint8_t i = 1; i <= TOTAL_STOPS; i++) {
      Serial.print(ROUTE_LENGTH_MM * i / (TOTAL_STOPS + 1), 0);
      if (i < TOTAL_STOPS) Serial.print(F(", "));
    }
    Serial.println(F(" mm"));
  } else {
    Serial.print(F(" every ")); Serial.print(DRIVE_SEGMENT_MS / 1000);
    Serial.println(F(" s of driving"));
  }
  Serial.print(F("# slow at ")); Serial.print(SLOW_DIST_CM, 0);
  Serial.print(F(" cm, bypass at ")); Serial.print(AVOID_DIST_CM, 0);
  Serial.print(F(" cm (")); Serial.print(CONFIRM_PINGS);
  Serial.print(F(" pings), safety stop at ")); Serial.print(SAFETY_STOP_CM, 0);
  Serial.println(F(" cm"));
  Serial.print(F("# bypass S-curve: lean ")); Serial.print(CURVE_ANGLE_DEG, 0);
  Serial.print(F(" deg, out ")); Serial.print(SIDE_STEP_MM, 0);
  Serial.print(F(" mm, forward ")); Serial.print(alongMm, 0);
  Serial.print(F(" mm | clearance "));
  Serial.print(SIDE_STEP_MM - ROBOT_HALF_WIDTH_MM - OBSTACLE_WIDTH_MM * 0.5f, 0);
  Serial.println(F(" mm"));
  Serial.println(F("# LEDs: green=driving  red=stopped  green+yellow=slowing  yellow=bypass"));
  if (AUTOSTART_MS > 0) {
    Serial.print(F("# AUTO-START in ")); Serial.print(AUTOSTART_MS / 1000);
    Serial.println(F(" s - press x to cancel"));
  }
  Serial.println(F("# w start | x stop | +/- speed | r reset | p telemetry"));
}

void loop() {
  const uint32_t now = millis();

  handleSerial(now);
  updateSensor(now);
  updateLeds(now);

  if (autoStartArmed && (now - armedAtMs >= AUTOSTART_MS)) {
    autoStartArmed = false;
    startRun(now);
  }

  if (now - lastControlMs >= CONTROL_INTERVAL_MS) {
    const float dt = (now - lastControlMs) / 1000.0f;
    lastControlMs = now;
    controlStep(now, dt);
  }

  if (telemetryOn && (now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS)) {
    lastTelemetryMs = now;
    sendTelemetry();
  }
}
