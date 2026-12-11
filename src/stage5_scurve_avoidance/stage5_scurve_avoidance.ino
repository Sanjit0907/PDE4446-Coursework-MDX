#include <Arduino.h>

// ============================================================
// TI-RSLK MAX - STAGE 5: ODOMETRY-BASED S-CURVE OBSTACLE AVOIDANCE
// Arduino Uno
//
// This replaces the stage 4 pivot-and-sidestep manoeuvre. What changed and
// why, compared with stage 4:
//
//   1. POSITION IS NOW TRACKED.  The robot integrates how far it has gone
//      ALONG the original line (routeMm) and how far it has drifted SIDEWAYS
//      from it (lateralMm). Stage 4 tracked neither, so it had no way of
//      knowing whether it had returned to the line.
//
//   2. HEADING IS NOW CONTROLLED.  A PD loop holds a commanded heading by
//      biasing the two wheel SPEED TARGETS, which the existing per-wheel PI
//      controllers then track. Stage 4 only matched wheel speeds, which does
//      not hold a heading: any error just accumulated.
//
//   3. CURVES INSTEAD OF PIVOTS.  The bypass is one continuous S-curve, never
//      stopping. A pivot in place scrubs the wheels sideways, which is the
//      worst case for slip, and the encoders cannot see slip. Arcs slip far
//      less, and the motion is smoother to watch.
//
//   4. THE MANOEUVRE ENDS ON MEASURED POSITION, NOT ON A COUNTED TURN.
//      Each leg exits when the odometry says the robot has actually moved far
//      enough sideways or far enough forward. Stage 4 counted encoder ticks
//      for a fixed 90 degree turn and hoped the geometry was right.
//
//   5. LINE HOLDING.  While driving normally, any remaining sideways offset is
//      steered out continuously (lateral error -> small heading target).
//      So an imperfect bypass is cleaned up instead of being permanent.
//
//   6. PROPORTIONAL SLOWDOWN.  Speed now ramps down linearly between
//      SLOW_DIST_CM and AVOID_DIST_CM instead of stepping from one value to
//      another, so the speed reduction is clearly visible.
//
//   7. MEDIAN-OF-3 ULTRASONIC, so one bad echo cannot launch the manoeuvre.
//
// KEPT FROM STAGE 4: quadrature encoders with direction, per-wheel PI speed
// control, the close-range safety stop, the three timed stops, the mode LEDs,
// and the 7 second auto-start.
//
// CONVENTIONS
//   heading: degrees, 0 = the route direction at the start of the run,
//            POSITIVE = left (counter-clockwise seen from above).
//   lateral: mm, POSITIVE = left of the original line.
//   The bypass goes to the RIGHT, so it uses negative headings and negative
//   lateral offsets.
//
// STILL UNVERIFIED - these decide whether the robot clears the cone:
//   COUNTS_PER_REV (720) and TRACK_WIDTH_MM (148) are both derived, not
//   measured. Heading here comes from the difference between the two wheels,
//   so it is only as good as the track width. Calibrate both (tests C1, C2)
//   before trusting the bypass. A gyro would remove this dependency entirely.
//
// Serial: w start now | x stop | + / - speed | r reset | p telemetry
// ============================================================

// -------------------- MOTOR PINS ----------------------------
const uint8_t PIN_PWM_L   = 5;
const uint8_t PIN_DIR_L   = 13;
const uint8_t PIN_PWM_R   = 6;
const uint8_t PIN_DIR_R   = 8;
const uint8_t PIN_SLEEP_L = 10;
const uint8_t PIN_SLEEP_R = 11;

// -------------------- ENCODER PINS --------------------------
const uint8_t PIN_ENC_L_A = 2;
const uint8_t PIN_ENC_L_B = 4;
const uint8_t PIN_ENC_R_A = 3;
const uint8_t PIN_ENC_R_B = 12;

const bool LEFT_MOTOR_INVERTED  = false;
const bool RIGHT_MOTOR_INVERTED = false;
const bool LEFT_ENC_INVERTED    = true;
const bool RIGHT_ENC_INVERTED   = true;

// -------------------- ULTRASONIC ----------------------------
const uint8_t TRIG_PIN = 9;
const uint8_t ECHO_PIN = 7;
const uint32_t ECHO_TIMEOUT_US = 12000;   // ~2 m. Caps how long pulseIn blocks.

// -------------------- MODE LEDS -----------------------------
const uint8_t PIN_LED_DRIVE = A0;   // green
const uint8_t PIN_LED_STOP  = A1;   // red
const uint8_t PIN_LED_AVOID = A2;   // yellow

const uint32_t IDLE_BLINK_MS      = 500;
const uint32_t IDLE_BLINK_FAST_MS = 125;

// -------------------- AUTOMATIC START -----------------------
// SAFETY: the robot drives off by itself this long after boot. Opening the
// Serial Monitor resets the Uno and restarts the countdown. Press x to cancel.
const uint32_t AUTOSTART_MS     = 7000;
const uint32_t FINAL_WARNING_MS = 2000;
bool autoStartArmed = (AUTOSTART_MS > 0);

// -------------------- GEOMETRY ------------------------------
const float WHEEL_DIAMETER_MM = 70.0f;
const float COUNTS_PER_REV    = 720.0f;   // CALIBRATE - test C1
const float TRACK_WIDTH_MM    = 148.0f;   // CALIBRATE - test C2, sets heading accuracy

const float MM_PER_TICK = (PI * WHEEL_DIAMETER_MM) / COUNTS_PER_REV;
const float DEG_PER_RAD = 57.29578f;

// -------------------- SPEEDS / PI ---------------------------
float KP = 0.20f;
float KI = 0.50f;

float targetSpeed = 120.0f;             // normal cruise, mm/s
const float AVOID_SPEED   = 70.0f;      // speed held through the whole bypass
const float SLOWEST_SPEED = 55.0f;      // speed at the avoidance trigger distance

// Feedforward. REPLACES the fixed BASE_PWM = 65 of stage 4.
//   pwm_ff = FF_OFFSET + FF_SLOPE * target
// Fitted to the measured point "PWM 29 held 120 mm/s" (test T1).
// The fixed 65 had to go: the curve legs ask one wheel for a very low speed,
// and a constant 65 would have driven it anyway, so no curve was possible.
const float FF_OFFSET = 8.0f;
const float FF_SLOPE  = 0.18f;

const int   PWM_MIN = 0;
const int   PWM_MAX = 150;
const float INTEGRAL_LIMIT = 60.0f;

// -------------------- HEADING CONTROL -----------------------
// Output is a wheel-speed DIFFERENCE in mm/s, which the per-wheel PI loops
// then actually deliver. 60 mm/s of difference over a 148 mm track turns the
// robot at roughly 23 deg/s.
// BOTH GAINS NEED TUNING ON THE ROBOT. Start here, then see the notes at the
// bottom of this file.
const float KP_HEAD = 4.0f;     // mm/s of wheel difference per degree of error
const float KD_HEAD = 0.8f;     // damping, per deg/s of turn rate
const float MAX_HEAD_CORR = 70.0f;

// Line holding: convert a sideways offset into a small heading target.
const float K_LAT_DEG_PER_MM = 0.10f;   // 10 mm off the line -> 1 degree of lean back
const float MAX_LAT_DEG      = 10.0f;

// -------------------- BYPASS SHAPE --------------------------
const float CURVE_ANGLE_DEG = 40.0f;   // heading held while moving sideways
const float RAMP_MM         = 120.0f;  // travel over which the heading target blends
const float SIDE_OFFSET_MM  = 240.0f;  // how far right of the line to pass the cone
const float PASS_MM         = 350.0f;  // forward travel alongside the cone
const float NEAR_LINE_MM    = 50.0f;   // "back on the line" tolerance for the return leg
const float LEG_MAX_MM      = 900.0f;  // per-leg distance cap, safety net
const uint32_t LEG_TIMEOUT_MS = 9000;  // per-leg time cap, safety net

// Clearance check, with the cone 130 mm wide and the robot 150 mm wide:
//   240 - 75 - 65 = 100 mm of clearance. Stage 4 had 30 mm.

// -------------------- OBSTACLE THRESHOLDS -------------------
const float SLOW_DIST_CM   = 70.0f;   // start slowing here
const float AVOID_DIST_CM  = 35.0f;   // start the S-curve here
const float CLEAR_DIST_CM  = 80.0f;   // hysteresis: back to full speed above this
const float SAFETY_STOP_CM = 15.0f;
const float SAFETY_RESUME_CM = 20.0f;

const uint32_t SENSOR_INTERVAL_MS = 60;

// -------------------- SEQUENCE ------------------------------
const uint32_t DRIVE_DURATION_MS = 3000;
const uint32_t STOP_DURATION_MS  = 1000;
const uint8_t  TOTAL_STOPS       = 3;

const uint32_t CONTROL_INTERVAL_MS   = 50;    // 20 Hz: fast enough for heading control
const uint32_t TELEMETRY_INTERVAL_MS = 200;

// -------------------- ENCODERS ------------------------------
volatile long ticksL = 0;
volatile long ticksR = 0;

void isrLeft() {
  int8_t d = (digitalRead(PIN_ENC_L_A) != digitalRead(PIN_ENC_L_B)) ? 1 : -1;
  ticksL += LEFT_ENC_INVERTED ? -d : d;
}
void isrRight() {
  int8_t d = (digitalRead(PIN_ENC_R_A) != digitalRead(PIN_ENC_R_B)) ? 1 : -1;
  ticksR += RIGHT_ENC_INVERTED ? -d : d;
}

long readTicks(volatile long &c) {
  noInterrupts();
  long v = c;
  interrupts();
  return v;
}

// -------------------- MOTORS --------------------------------
int pwmL = 0, pwmR = 0;

void driveMotor(uint8_t pwmPin, uint8_t dirPin, bool inverted, int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm == 0) { analogWrite(pwmPin, 0); return; }   // EN low = DRV8838 brake
  bool forward = (pwm > 0) != inverted;
  digitalWrite(dirPin, forward ? LOW : HIGH);
  analogWrite(pwmPin, abs(pwm));
}

void stopMotors() {
  pwmL = 0; pwmR = 0;
  driveMotor(PIN_PWM_L, PIN_DIR_L, LEFT_MOTOR_INVERTED, 0);
  driveMotor(PIN_PWM_R, PIN_DIR_R, RIGHT_MOTOR_INVERTED, 0);
}

// -------------------- PER-WHEEL PI --------------------------
float integralL = 0.0f, integralR = 0.0f;
float velocityL = 0.0f, velocityR = 0.0f;
long  previousTicksL = 0, previousTicksR = 0;

int calculatePI(float target, float measured, float &integral, float dt) {
  if (target < 1.0f) { integral = 0.0f; return 0; }   // asked to stop: stop

  float error = target - measured;
  float cand = constrain(integral + KI * error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  float ff   = FF_OFFSET + FF_SLOPE * target;
  float out  = ff + KP * error + cand;
  float lim  = constrain(out, (float)PWM_MIN, (float)PWM_MAX);

  // Anti-windup: integrate only when not saturated, or when the error would
  // bring the output back out of saturation.
  if (out == lim || (out > PWM_MAX && error < 0) || (out < PWM_MIN && error > 0)) {
    integral = cand;
  }
  return (int)lim;
}

void resetDriveController() {
  integralL = 0.0f; integralR = 0.0f;
  pwmL = 0; pwmR = 0;
  previousTicksL = readTicks(ticksL);
  previousTicksR = readTicks(ticksR);
  velocityL = 0.0f; velocityR = 0.0f;
}

// -------------------- ODOMETRY ------------------------------
// The piece stage 4 was missing. Each control tick, the two wheel distances
// give both how far the robot moved and how much it rotated; the heading then
// splits that movement into along-the-line and sideways-from-the-line parts.
float headingDeg   = 0.0f;   // 0 = route direction, + = left
float headingRate  = 0.0f;   // deg/s
float routeMm      = 0.0f;   // distance along the original line
float lateralMm    = 0.0f;   // sideways offset, + = left of the line
float odometerMm   = 0.0f;   // total path length, used for leg distances

long odoPrevL = 0, odoPrevR = 0;

void resetOdometry() {
  headingDeg = 0.0f; headingRate = 0.0f;
  routeMm = 0.0f; lateralMm = 0.0f; odometerMm = 0.0f;
  odoPrevL = readTicks(ticksL);
  odoPrevR = readTicks(ticksR);
}

void updateOdometry(float dt) {
  const long l = readTicks(ticksL), r = readTicks(ticksR);
  const float dL = (l - odoPrevL) * MM_PER_TICK;
  const float dR = (r - odoPrevR) * MM_PER_TICK;
  odoPrevL = l; odoPrevR = r;

  const float d  = 0.5f * (dL + dR);                      // forward movement, mm
  const float dTh = ((dR - dL) / TRACK_WIDTH_MM) * DEG_PER_RAD;   // rotation, deg

  // Integrate at the mid-point heading: more accurate over a curve than using
  // the heading from either end of the interval.
  const float midRad = (headingDeg + 0.5f * dTh) / DEG_PER_RAD;

  headingDeg += dTh;
  headingRate = (dt > 0.0f) ? (dTh / dt) : 0.0f;

  routeMm    += d * cos(midRad);
  lateralMm  += d * sin(midRad);
  odometerMm += fabs(d);
}

// -------------------- HEADING CONTROL -----------------------
// Turns a heading error into a wheel-speed difference, then hands two speed
// targets to the per-wheel PI loops. Both targets stay >= 0, so the robot
// curves rather than pivoting.
void driveHeading(float speed, float targetHeadingDeg, float dt) {
  const float err  = targetHeadingDeg - headingDeg;
  float corr = KP_HEAD * err - KD_HEAD * headingRate;
  corr = constrain(corr, -MAX_HEAD_CORR, MAX_HEAD_CORR);

  const float tL = max(0.0f, speed - corr);
  const float tR = max(0.0f, speed + corr);

  pwmL = calculatePI(tL, velocityL, integralL, dt);
  pwmR = calculatePI(tR, velocityR, integralR, dt);

  driveMotor(PIN_PWM_L, PIN_DIR_L, LEFT_MOTOR_INVERTED, pwmL);
  driveMotor(PIN_PWM_R, PIN_DIR_R, RIGHT_MOTOR_INVERTED, pwmR);
}

// Small heading target that steers the robot back onto the original line.
float lineHoldHeading() {
  return constrain(-K_LAT_DEG_PER_MM * lateralMm, -MAX_LAT_DEG, MAX_LAT_DEG);
}

// -------------------- ULTRASONIC ----------------------------
float usBuf[3] = {999.0f, 999.0f, 999.0f};
uint8_t usIdx = 0;
float obstacleCm = 999.0f;
uint32_t lastPingMs = 0;

float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  const unsigned long us = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (us == 0) return -1.0f;
  return (us * 0.0343f) / 2.0f;
}

float median3(float a, float b, float c) {
  float t;
  if (a > b) { t = a; a = b; b = t; }
  if (b > c) { t = b; b = c; c = t; }
  if (a > b) { t = a; a = b; b = t; }
  return b;
}

void updateUltrasonic(uint32_t now) {
  if (now - lastPingMs < SENSOR_INTERVAL_MS) return;
  lastPingMs = now;
  float d = readDistanceCm();
  if (d <= 0.0f) d = 999.0f;          // no echo = nothing in range
  usBuf[usIdx] = d;
  usIdx = (usIdx + 1) % 3;
  obstacleCm = median3(usBuf[0], usBuf[1], usBuf[2]);
}

// -------------------- STATES --------------------------------
// Plain constants: the Arduino IDE generates prototypes above type
// definitions, so an enum named in a function signature fails to compile.
const uint8_t ST_IDLE    = 0;
const uint8_t ST_DRIVING = 1;   // normal driving, three timed stops pending
const uint8_t ST_STOPPED = 2;   // one of the three 1 s stops
const uint8_t ST_CRUISE  = 3;   // stops done, still running the route
const uint8_t ST_AVOID   = 4;
const uint8_t ST_DONE    = 5;

uint8_t robotState = ST_IDLE;
uint8_t resumeState = ST_DRIVING;
uint8_t completedStops = 0;

uint32_t stateStartMs = 0;
uint32_t lastControlMs = 0;
uint32_t lastTelemetryMs = 0;
bool telemetryOn = true;

bool safetyStopActive = false;
bool obstacleNear = false;        // inside SLOW_DIST_CM: drives the yellow LED
uint32_t safetyStopStartMs = 0;

// -------------------- BYPASS LEGS ---------------------------
const uint8_t LEG_CURVE_OUT  = 0;   // swing out to -CURVE_ANGLE
const uint8_t LEG_PASS       = 1;   // straighten up and run past the cone
const uint8_t LEG_CURVE_BACK = 2;   // swing back toward the line
const uint8_t LEG_REALIGN    = 3;   // straighten onto the route heading
const uint8_t LEG_DONE       = 4;

const char LEG_NAMES[5][12] = { "CURVE_OUT", "PASS", "CURVE_BACK", "REALIGN", "DONE" };

uint8_t leg = LEG_CURVE_OUT;
float legFromDeg = 0.0f, legToDeg = 0.0f;
float legStartRoute = 0.0f, legStartOdo = 0.0f;
uint32_t legStartMs = 0, avoidStartMs = 0;

void beginLeg(uint8_t l) {
  leg = l;
  legStartRoute = routeMm;
  legStartOdo   = odometerMm;
  legStartMs    = millis();
  integralL = 0.0f; integralR = 0.0f;

  switch (l) {
    case LEG_CURVE_OUT:  legFromDeg = headingDeg;       legToDeg = -CURVE_ANGLE_DEG; break;
    case LEG_PASS:       legFromDeg = headingDeg;       legToDeg = 0.0f;             break;
    case LEG_CURVE_BACK: legFromDeg = headingDeg;       legToDeg = +CURVE_ANGLE_DEG; break;
    case LEG_REALIGN:    legFromDeg = headingDeg;       legToDeg = 0.0f;             break;
    default: break;
  }

  if (l != LEG_DONE) {
    Serial.print(F("# leg "));
    Serial.print(LEG_NAMES[l]);
    Serial.print(F(": heading "));
    Serial.print(legFromDeg, 1);
    Serial.print(F(" -> "));
    Serial.print(legToDeg, 1);
    Serial.print(F(" deg, lateral "));
    Serial.print(lateralMm, 0);
    Serial.println(F(" mm"));
  }
}

void beginAvoidance() {
  if (robotState == ST_AVOID || safetyStopActive) return;
  resumeState = robotState;
  avoidStartMs = millis();
  robotState = ST_AVOID;
  resetDriveController();

  Serial.println();
  Serial.println(F("# ===== S-CURVE BYPASS (right side) ====="));
  Serial.print(F("# side offset "));   Serial.print(SIDE_OFFSET_MM, 0);
  Serial.print(F(" mm, pass "));       Serial.print(PASS_MM, 0);
  Serial.print(F(" mm, curve angle ")); Serial.print(CURVE_ANGLE_DEG, 0);
  Serial.println(F(" deg"));

  beginLeg(LEG_CURVE_OUT);
}

void finishAvoidance() {
  const uint32_t elapsed = millis() - avoidStartMs;
  // The three-second driving clock must not count the detour.
  if (resumeState == ST_DRIVING) stateStartMs += elapsed;

  robotState = resumeState;
  for (uint8_t i = 0; i < 3; i++) usBuf[i] = 999.0f;   // forget the cone
  obstacleCm = 999.0f;
  obstacleNear = false;
  resetDriveController();
  lastControlMs = millis();

  Serial.print(F("# ===== BYPASS COMPLETE in "));
  Serial.print(elapsed);
  Serial.print(F(" ms, lateral error "));
  Serial.print(lateralMm, 0);
  Serial.print(F(" mm, heading "));
  Serial.print(headingDeg, 1);
  Serial.println(F(" deg ====="));
  Serial.println(F("# line holding will steer out the remaining offset"));
}

// Has this leg reached its goal? Each test is on MEASURED position, which is
// the whole point of the change from stage 4.
bool legComplete() {
  const float legDist = odometerMm - legStartOdo;

  switch (leg) {
    case LEG_CURVE_OUT:
      // Far enough right? The next leg's ramp adds a little more, so stop short.
      return lateralMm <= -(SIDE_OFFSET_MM - 40.0f);
    case LEG_PASS:
      return (routeMm - legStartRoute) >= PASS_MM;
    case LEG_CURVE_BACK:
      return lateralMm >= -NEAR_LINE_MM;
    case LEG_REALIGN:
      return legDist >= RAMP_MM || fabs(headingDeg) < 3.0f;
    default:
      return true;
  }
}

void updateAvoidance(uint32_t now, float dt) {
  if (safetyStopActive) { stopMotors(); return; }

  const float legDist = odometerMm - legStartOdo;

  // Safety nets. If a leg cannot finish, move on rather than grinding away:
  // the line-hold in normal driving is the backstop.
  const bool overrun = (legDist >= LEG_MAX_MM) || (now - legStartMs >= LEG_TIMEOUT_MS);
  if (overrun) {
    Serial.print(F("# leg "));
    Serial.print(LEG_NAMES[leg]);
    Serial.println(F(" hit its limit - moving on"));
  }

  if (legComplete() || overrun) {
    if (leg >= LEG_REALIGN) { beginLeg(LEG_DONE); finishAvoidance(); return; }
    beginLeg((uint8_t)(leg + 1));
    return;
  }

  // Blend the heading target over RAMP_MM so the turn is a smooth arc rather
  // than a step the controller has to chase.
  const float k = constrain(legDist / RAMP_MM, 0.0f, 1.0f);
  const float target = legFromDeg + (legToDeg - legFromDeg) * k;

  driveHeading(AVOID_SPEED, target, dt);
}

// -------------------- SPEED vs DISTANCE ---------------------
// Linear ramp from the cruise speed at SLOW_DIST_CM down to SLOWEST_SPEED at
// AVOID_DIST_CM, so the slowdown is gradual and clearly visible.
float speedForObstacle() {
  if (obstacleCm >= SLOW_DIST_CM) return targetSpeed;
  if (obstacleCm <= AVOID_DIST_CM) return SLOWEST_SPEED;
  const float f = (obstacleCm - AVOID_DIST_CM) / (SLOW_DIST_CM - AVOID_DIST_CM);
  return SLOWEST_SPEED + f * (targetSpeed - SLOWEST_SPEED);
}

// -------------------- LEDS ----------------------------------
void updateLeds(uint32_t now) {
  bool g = false, r = false, y = false;

  if (safetyStopActive)              { r = true; y = true; }
  else if (robotState == ST_AVOID)   { y = true; }
  else if (robotState == ST_STOPPED) { r = true; }
  else if (robotState == ST_DONE)    { r = true; }
  else if (robotState == ST_DRIVING || robotState == ST_CRUISE) {
    g = true;
    if (obstacleNear) y = true;      // slowed but still driving
  } else {
    uint32_t period = IDLE_BLINK_MS;
    if (autoStartArmed && now < AUTOSTART_MS &&
        (AUTOSTART_MS - now) <= FINAL_WARNING_MS) period = IDLE_BLINK_FAST_MS;
    g = ((now / period) % 2) == 0;
  }

  digitalWrite(PIN_LED_DRIVE, g ? HIGH : LOW);
  digitalWrite(PIN_LED_STOP,  r ? HIGH : LOW);
  digitalWrite(PIN_LED_AVOID, y ? HIGH : LOW);
}

// -------------------- SEQUENCE ------------------------------
void startSequence() {
  stopMotors();
  completedStops = 0;
  safetyStopActive = false;
  obstacleNear = false;
  for (uint8_t i = 0; i < 3; i++) usBuf[i] = 999.0f;
  obstacleCm = 999.0f;

  resetDriveController();
  resetOdometry();                 // this direction is now "straight ahead"

  robotState = ST_DRIVING;
  stateStartMs = millis();
  lastControlMs = stateStartMs;

  Serial.println(F("# run started: 3 x (drive 3 s, stop 1 s), then continue"));
  Serial.print(F("# slow from ")); Serial.print(SLOW_DIST_CM, 0);
  Serial.print(F(" cm, bypass at ")); Serial.print(AVOID_DIST_CM, 0);
  Serial.println(F(" cm"));
}

void cancelSequence() {
  if (autoStartArmed) { autoStartArmed = false; Serial.println(F("# auto-start cancelled")); }
  stopMotors();
  integralL = 0.0f; integralR = 0.0f;
  robotState = ST_IDLE;
  completedStops = 0;
  safetyStopActive = false;
  obstacleNear = false;
  velocityL = 0.0f; velocityR = 0.0f;
  Serial.println(F("# stopped"));
}

void updateSequence(uint32_t now) {
  if (robotState == ST_DRIVING && !safetyStopActive &&
      now - stateStartMs >= DRIVE_DURATION_MS) {
    stopMotors();
    integralL = 0.0f; integralR = 0.0f;
    velocityL = 0.0f; velocityR = 0.0f;
    completedStops++;
    robotState = ST_STOPPED;
    stateStartMs = now;
    Serial.print(F("# stop ")); Serial.print(completedStops);
    Serial.println(F(" of 3"));
  }
  else if (robotState == ST_STOPPED && now - stateStartMs >= STOP_DURATION_MS) {
    resetDriveController();
    stateStartMs = now;
    lastControlMs = now;
    if (completedStops < TOTAL_STOPS) {
      robotState = ST_DRIVING;
      Serial.println(F("# resuming"));
    } else {
      robotState = ST_CRUISE;
      Serial.println(F("# three stops done - continuing along the route"));
    }
  }
}

// -------------------- OBSTACLE RESPONSE ---------------------
void updateObstacleResponse(uint32_t now) {
  const bool driving = (robotState == ST_DRIVING || robotState == ST_CRUISE);

  // Close-range safety stop. Active while driving AND on the forward pass leg
  // of the bypass; during the curve legs the sensor points off to the side, so
  // what it sees there is not in the robot's path.
  const bool sensorUseful = driving || (robotState == ST_AVOID && leg == LEG_PASS);

  if (!sensorUseful) { safetyStopActive = false; return; }

  if (!safetyStopActive && obstacleCm <= SAFETY_STOP_CM) {
    safetyStopActive = true;
    safetyStopStartMs = now;
    stopMotors();
    resetDriveController();
    Serial.println(F("# SAFETY STOP - obstacle under 15 cm"));
  } else if (safetyStopActive && obstacleCm >= SAFETY_RESUME_CM) {
    safetyStopActive = false;
    // Do not let the stop eat into a three-second driving leg.
    if (robotState == ST_DRIVING) stateStartMs += (now - safetyStopStartMs);
    resetDriveController();
    lastControlMs = now;
    Serial.println(F("# safety stop cleared"));
  }

  if (!driving || safetyStopActive) return;

  // Yellow-LED / "slowed" flag, with hysteresis.
  if (!obstacleNear && obstacleCm <= SLOW_DIST_CM) {
    obstacleNear = true;
    Serial.print(F("# obstacle at ")); Serial.print(obstacleCm, 0);
    Serial.println(F(" cm - slowing"));
  } else if (obstacleNear && obstacleCm >= CLEAR_DIST_CM) {
    obstacleNear = false;
    Serial.println(F("# path clear - full speed"));
  }

  if (obstacleCm <= AVOID_DIST_CM) beginAvoidance();
}

// -------------------- SERIAL --------------------------------
void handleSerial() {
  while (Serial.available()) {
    const char c = Serial.read();
    switch (c) {
      case 'w': case 'W': autoStartArmed = false; startSequence(); break;
      case 'x': case 'X': case ' ': cancelSequence(); break;
      case '+': case '=':
        targetSpeed = min(250.0f, targetSpeed + 10.0f);
        Serial.print(F("# cruise speed ")); Serial.println(targetSpeed);
        break;
      case '-': case '_':
        targetSpeed = max(40.0f, targetSpeed - 10.0f);
        Serial.print(F("# cruise speed ")); Serial.println(targetSpeed);
        break;
      case 'r': case 'R':
        noInterrupts(); ticksL = 0; ticksR = 0; interrupts();
        resetOdometry(); resetDriveController();
        Serial.println(F("# counts and odometry reset"));
        break;
      case 'p': case 'P': telemetryOn = !telemetryOn; break;
      default: break;
    }
  }
}

// -------------------- AUTO START ----------------------------
void updateAutoStart(uint32_t now) {
  static uint8_t lastPrinted = 255;
  if (!autoStartArmed || robotState != ST_IDLE) return;

  if (now >= AUTOSTART_MS) {
    autoStartArmed = false;
    Serial.println(F("# AUTO-START"));
    startSequence();
    return;
  }
  const uint8_t remaining = (uint8_t)((AUTOSTART_MS - now + 999UL) / 1000UL);
  if (remaining != lastPrinted) {
    lastPrinted = remaining;
    Serial.print(F("# starting in ")); Serial.print(remaining);
    Serial.println(F(" s   (x to cancel)"));
  }
}

// -------------------- TELEMETRY -----------------------------
void printState() {
  switch (robotState) {
    case ST_IDLE:    Serial.print(F("IDLE"));    break;
    case ST_DRIVING: Serial.print(F("DRIVING")); break;
    case ST_STOPPED: Serial.print(F("STOPPED")); break;
    case ST_CRUISE:  Serial.print(F("CRUISE"));  break;
    case ST_AVOID:   Serial.print(F("AVOID"));   break;
    case ST_DONE:    Serial.print(F("DONE"));    break;
  }
}

// -------------------- SETUP ---------------------------------
void setup() {
  Serial.begin(115200);

  pinMode(PIN_PWM_L, OUTPUT); pinMode(PIN_DIR_L, OUTPUT);
  pinMode(PIN_PWM_R, OUTPUT); pinMode(PIN_DIR_R, OUTPUT);
  pinMode(PIN_SLEEP_L, OUTPUT); pinMode(PIN_SLEEP_R, OUTPUT);
  analogWrite(PIN_PWM_L, 0); analogWrite(PIN_PWM_R, 0);
  digitalWrite(PIN_SLEEP_L, HIGH); digitalWrite(PIN_SLEEP_R, HIGH);

  pinMode(PIN_LED_DRIVE, OUTPUT); pinMode(PIN_LED_STOP, OUTPUT); pinMode(PIN_LED_AVOID, OUTPUT);
  digitalWrite(PIN_LED_DRIVE, LOW); digitalWrite(PIN_LED_STOP, LOW); digitalWrite(PIN_LED_AVOID, LOW);

  pinMode(PIN_ENC_L_A, INPUT); pinMode(PIN_ENC_L_B, INPUT);
  pinMode(PIN_ENC_R_A, INPUT); pinMode(PIN_ENC_R_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrRight, CHANGE);

  pinMode(TRIG_PIN, OUTPUT); pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  const uint32_t now = millis();
  lastControlMs = now; lastTelemetryMs = now; lastPingMs = now;
  resetDriveController();
  resetOdometry();

  Serial.println();
  Serial.println(F("# TI-RSLK MAX - stage 5, odometry-based S-curve bypass"));
  Serial.print(F("# mm per tick "));      Serial.print(MM_PER_TICK, 4);
  Serial.print(F(", track "));            Serial.print(TRACK_WIDTH_MM, 0);
  Serial.println(F(" mm  (BOTH NEED CALIBRATION)"));
  Serial.print(F("# slow at "));          Serial.print(SLOW_DIST_CM, 0);
  Serial.print(F(" cm, bypass at "));     Serial.print(AVOID_DIST_CM, 0);
  Serial.print(F(" cm, safety stop at "));Serial.print(SAFETY_STOP_CM, 0);
  Serial.println(F(" cm"));
  Serial.println(F("# LEDs: A0 green driving, A1 red stopped, A2 yellow obstacle"));
  if (AUTOSTART_MS > 0) {
    Serial.print(F("# AUTO-START: the robot drives off by itself in "));
    Serial.print(AUTOSTART_MS / 1000);
    Serial.println(F(" s. Press x to cancel."));
  }
  Serial.println(F("# w start now | x stop | +/- speed | r reset | p telemetry"));
}

// -------------------- LOOP ----------------------------------
void loop() {
  handleSerial();

  uint32_t now = millis();
  updateAutoStart(now);
  updateUltrasonic(now);
  updateObstacleResponse(now);

  if (now - lastControlMs >= CONTROL_INTERVAL_MS) {
    const float dt = (now - lastControlMs) / 1000.0f;
    lastControlMs = now;

    // Wheel speeds, then position. Odometry runs in EVERY state, so the
    // robot's idea of where it is stays correct through stops and curves.
    const long l = readTicks(ticksL), r = readTicks(ticksR);
    velocityL = ((l - previousTicksL) * MM_PER_TICK) / dt;
    velocityR = ((r - previousTicksR) * MM_PER_TICK) / dt;
    previousTicksL = l; previousTicksR = r;

    updateOdometry(dt);

    if (safetyStopActive) {
      stopMotors();
    } else if (robotState == ST_AVOID) {
      updateAvoidance(now, dt);
    } else {
      updateSequence(now);
      if (robotState == ST_DRIVING || robotState == ST_CRUISE) {
        // Normal driving: hold the line by steering, not by matching speeds.
        driveHeading(speedForObstacle(), lineHoldHeading(), dt);
      } else {
        stopMotors();
      }
    }
  }

  now = millis();
  updateLeds(now);

  if (telemetryOn && now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryMs = now;
    Serial.print(F("STATE,"));   printState();
    Serial.print(F(",LEG,"));
    Serial.print(robotState == ST_AVOID ? LEG_NAMES[leg] : "-");
    Serial.print(F(",DIST_CM,"));
    if (obstacleCm > 400.0f) Serial.print(F("none")); else Serial.print(obstacleCm, 1);
    Serial.print(F(",HEAD,"));   Serial.print(headingDeg, 1);
    Serial.print(F(",ROUTE,"));  Serial.print(routeMm, 0);
    Serial.print(F(",LAT,"));    Serial.print(lateralMm, 0);
    Serial.print(F(",VL,"));     Serial.print(velocityL, 0);
    Serial.print(F(",VR,"));     Serial.print(velocityR, 0);
    Serial.print(F(",PWM_L,"));  Serial.print(pwmL);
    Serial.print(F(",PWM_R,"));  Serial.print(pwmR);
    Serial.print(F(",TICKS_L,"));Serial.print(readTicks(ticksL));
    Serial.print(F(",TICKS_R,"));Serial.println(readTicks(ticksR));
  }
}

// ============================================================
// TUNING NOTES - read before the first floor test
//
// 1. CALIBRATE FIRST. Heading comes from the difference between the two wheel
//    distances, so it is only as accurate as TRACK_WIDTH_MM and
//    COUNTS_PER_REV. Run test C1 (drive a measured 1 m, read the ticks) and
//    test C2 (command a known turn, measure the angle with a protractor).
//    Without these, HEAD in the telemetry is a plausible-looking guess.
//
// 2. HEADING GAINS. With the wheels on blocks, send w and watch HEAD.
//      HEAD oscillates around 0          -> KP_HEAD too high, or KD_HEAD too low
//      HEAD drifts and is never pulled back -> KP_HEAD too low
//      The robot visibly wags as it drives -> lower KP_HEAD, raise KD_HEAD
//    Change one gain at a time, by about 30 % each step.
//
// 3. LINE HOLDING. Start the robot deliberately 100 mm to one side of a chalk
//    line and watch it converge. Too slow -> raise K_LAT_DEG_PER_MM.
//    Overshooting side to side -> lower it, or lower MAX_LAT_DEG.
//
// 4. BYPASS SHAPE. Dry-run it with NO cone, on a chalk line. At the end,
//    "lateral error" in the serial log should be under about 50 mm, and
//    line holding should remove the rest within a metre. If the robot ends up
//    far off, suspect calibration (point 1) before touching the gains.
//
// 5. A GYRO WOULD REMOVE POINT 1 ENTIRELY. An MPU-6050 measures heading
//    directly, so wheel-size and track-width error stop mattering. That is
//    the single biggest accuracy upgrade available here.
// ============================================================
