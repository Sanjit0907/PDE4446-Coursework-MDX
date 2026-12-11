
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ============================================================
// TI-RSLK MAX - STAGE 7
//
// OPTION B:
// CURVE OUT -> STRAIGHT PASS -> CURVE BACK -> REALIGN
//
// Normal driving: Encoder PI
// Avoidance: Gyro heading control + encoder PI
//
// Gyro convention verified by user:
// LEFT rotation  = positive heading
// RIGHT rotation = negative heading
//
// Three scheduled stops:
// 3 seconds driving + 1 second stopped, repeated 3 times.
//
// Global forward journey limit: 3620 mm
//
// No per-phase watchdogs.
// ============================================================


// ============================================================
// 1. HARDWARE PINS
// ============================================================

// Motors
const uint8_t PIN_PWM_L = 5;
const uint8_t PIN_DIR_L = 13;

const uint8_t PIN_PWM_R = 6;
const uint8_t PIN_DIR_R = 8;

const uint8_t PIN_SLEEP_L = 10;
const uint8_t PIN_SLEEP_R = 11;

// Encoders
const uint8_t PIN_ENC_L_A = 2;
const uint8_t PIN_ENC_L_B = 4;

const uint8_t PIN_ENC_R_A = 3;
const uint8_t PIN_ENC_R_B = 12;

// Ultrasonic
const uint8_t TRIG_PIN = 9;
const uint8_t ECHO_PIN = 7;

// LEDs
const uint8_t PIN_LED_DRIVE = A0;
const uint8_t PIN_LED_STOP = A1;
const uint8_t PIN_LED_AVOID = A2;


// ============================================================
// 2. MOTOR AND ENCODER DIRECTIONS
// ============================================================

const bool LEFT_MOTOR_INVERTED = false;
const bool RIGHT_MOTOR_INVERTED = false;

const bool LEFT_ENC_INVERTED = true;
const bool RIGHT_ENC_INVERTED = true;


// ============================================================
// 3. ROBOT GEOMETRY AND ENCODER CALIBRATION
// ============================================================

const float WHEEL_DIAMETER_MM = 70.0f;
const float COUNTS_PER_REV = 607.0f;
const float TRACK_WIDTH_MM = 148.0f;

const float JOURNEY_LIMIT_MM = 3620.0f;

const float MM_PER_TICK =
  (PI * WHEEL_DIAMETER_MM) / COUNTS_PER_REV;

const float DEG_PER_RAD = 57.2957795f;


// ============================================================
// 4. NORMAL STRAIGHT-DRIVING PI CONTROLLER
// ============================================================

float KP = 0.20f;
float KI = 0.50f;

float targetSpeed = 120.0f;

const float BASE_PWM = 65.0f;
const int PWM_MIN = 0;
const int PWM_MAX = 150;

const float INTEGRAL_LIMIT = 60.0f;


// ============================================================
// 5. OBSTACLE SPEED
// ============================================================

const float OBSTACLE_SPEED = 60.0f;
const float AVOIDANCE_SPEED = 70.0f;


// ============================================================
// 6. OPTION B - ARC PARAMETERS
// ============================================================

// Maximum requested heading during the curves.
const float CURVE_ANGLE_DEG = 40.0f;

// Distance used to gradually introduce the curve
// and gradually straighten it.
const float RAMP_MM = 120.0f;

// Desired lateral displacement to the right.
const float SIDE_OFFSET_MM = 195.0f;

// Forward distance during the straight passing phase.
const float PASS_MM = 150.0f;

// Start return realignment when within this distance
// of the original line.
const float NEAR_LINE_MM = 35.0f;


// ============================================================
// 7. AVOIDANCE HEADING CONTROLLER
// ============================================================

const float KP_HEAD = 1.2f;
const float KD_HEAD = 0.5f;

const float MAX_HEAD_CORR = 25.0f;
const float MAX_CORR_SLEW_PER_SEC = 70.0f;

float smoothedHeadingCorrection = 0.0f;

// Lateral correction during final realignment.
const float K_LAT_DEG_PER_MM = 0.10f;
const float MAX_LAT_DEG = 10.0f;


// ============================================================
// 8. ULTRASONIC SETTINGS
// ============================================================

const uint32_t ECHO_TIMEOUT_US = 25000UL;

const uint32_t SENSOR_INTERVAL_MS = 100;

const float OBSTACLE_DETECT_CM = 70.0f;
const float OBSTACLE_CLEAR_CM = 80.0f;

const float AVOIDANCE_TRIGGER_CM = 33.0f;

const float SAFETY_STOP_CM = 15.0f;
const float SAFETY_RESUME_CM = 20.0f;

float distanceCm = 999.0f;

float usBuf[3] = {
  999.0f, 999.0f, 999.0f
};

uint8_t usIdx = 0;
bool usBufferPrimed = false;

bool obstacleDetected = false;
bool safetyStopActive = false;

bool safetyStopPausedDriveTimer = false;

uint32_t safetyStopStartMs = 0;
uint32_t lastSensorReadMs = 0;


// ============================================================
// 9. SCHEDULED STOP SETTINGS
// ============================================================

const uint32_t DRIVE_DURATION_MS = 3000UL;
const uint32_t STOP_DURATION_MS = 1000UL;

const uint8_t TOTAL_STOPS = 3;


// ============================================================
// 10. CONTROL TIMING
// ============================================================

const uint32_t CONTROL_INTERVAL_MS = 100UL;
const uint32_t TELEMETRY_INTERVAL_MS = 200UL;

const uint32_t AUTOSTART_MS = 7000UL;

uint32_t lastControlMs = 0;
uint32_t lastTelemetryMs = 0;

uint32_t armedAtMs = 0;

bool autoStartArmed = true;
bool telemetryOn = true;


// ============================================================
// 11. ENCODER VARIABLES
// ============================================================

volatile long ticksL = 0;
volatile long ticksR = 0;

long previousTicksL = 0;
long previousTicksR = 0;

float velocityL = 0.0f;
float velocityR = 0.0f;

float integralL = 0.0f;
float integralR = 0.0f;

int pwmL = 0;
int pwmR = 0;


// ============================================================
// 12. ENCODER INTERRUPTS
// ============================================================

void isrLeft() {

  int8_t direction =
    (digitalRead(PIN_ENC_L_A) !=
     digitalRead(PIN_ENC_L_B))
    ? 1 : -1;

  ticksL += LEFT_ENC_INVERTED
    ? -direction
    : direction;
}


void isrRight() {

  int8_t direction =
    (digitalRead(PIN_ENC_R_A) !=
     digitalRead(PIN_ENC_R_B))
    ? 1 : -1;

  ticksR += RIGHT_ENC_INVERTED
    ? -direction
    : direction;
}


long readTicks(volatile long &counter) {

  noInterrupts();

  long value = counter;

  interrupts();

  return value;
}


// ============================================================
// 13. MOTOR CONTROL
// ============================================================

void driveMotor(
  uint8_t pwmPin,
  uint8_t dirPin,
  bool inverted,
  int pwm
) {

  pwm = constrain(pwm, -255, 255);

  if (pwm == 0) {
    analogWrite(pwmPin, 0);
    return;
  }

  bool forward = (pwm > 0) != inverted;

  digitalWrite(
    dirPin,
    forward ? LOW : HIGH
  );

  analogWrite(pwmPin, abs(pwm));
}


void stopMotors() {

  pwmL = 0;
  pwmR = 0;

  driveMotor(
    PIN_PWM_L,
    PIN_DIR_L,
    LEFT_MOTOR_INVERTED,
    0
  );

  driveMotor(
    PIN_PWM_R,
    PIN_DIR_R,
    RIGHT_MOTOR_INVERTED,
    0
  );
}


// ============================================================
// 14. RESET PI CONTROLLER
// ============================================================

void resetDriveController() {

  integralL = 0.0f;
  integralR = 0.0f;

  pwmL = 0;
  pwmR = 0;

  previousTicksL = readTicks(ticksL);
  previousTicksR = readTicks(ticksR);

  velocityL = 0.0f;
  velocityR = 0.0f;
}


// ============================================================
// 15. PI MOTOR CONTROLLER
// ============================================================

int calculatePI(
  float target,
  float measured,
  float &integral,
  float dt
) {

  if (target < 1.0f) {
    integral = 0.0f;
    return 0;
  }

  float error = target - measured;

  float candidateIntegral =
    integral + KI * error * dt;

  candidateIntegral = constrain(
    candidateIntegral,
    -INTEGRAL_LIMIT,
    INTEGRAL_LIMIT
  );

  float output =
    BASE_PWM +
    KP * error +
    candidateIntegral;

  float limitedOutput = constrain(
    output,
    (float)PWM_MIN,
    (float)PWM_MAX
  );

  if (
    output == limitedOutput ||
    (output > PWM_MAX && error < 0.0f) ||
    (output < PWM_MIN && error > 0.0f)
  ) {
    integral = candidateIntegral;
  }

  return (int)limitedOutput;
}


// ============================================================
// 16. MPU-6050 SETTINGS
// ============================================================

const uint8_t MPU_ADDR = 0x68;

const float GYRO_SCALE = 65.5f;

// LEFT = positive, RIGHT = negative.
const bool GYRO_Z_INVERTED = false;

const float GYRO_DEADBAND_DPS = 0.30f;

const int GYRO_CAL_SAMPLES = 500;

float gyroZOffset = 0.0f;

bool gyroOk = false;

uint32_t lastGyroUs = 0;

float gyroRateDps = 0.0f;

float gyroHeadingGlobalDeg = 0.0f;

float headingZeroDeg = 0.0f;
float headingZeroEncoderDeg = 0.0f;

float encoderHeadingGlobalDeg = 0.0f;


// ============================================================
// 17. MPU-6050 LOW-LEVEL FUNCTIONS
// ============================================================

bool mpuWrite(uint8_t reg, uint8_t val) {

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(reg);
  Wire.write(val);

  return Wire.endTransmission(true) == 0;
}


int16_t readGyroZRaw() {

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(0x47);

  if (Wire.endTransmission(false) != 0) {
    return 0;
  }

  Wire.requestFrom(
    MPU_ADDR,
    (uint8_t)2,
    (uint8_t)true
  );

  if (Wire.available() < 2) {
    return 0;
  }

  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();

  return (int16_t)(
    ((uint16_t)hi << 8) | lo
  );
}


float measureGyroBias(int samples) {

  long sum = 0;

  for (int i = 0; i < samples; i++) {

    sum += readGyroZRaw();

    delay(2);
  }

  return (float)sum / (float)samples;
}


bool initIMU() {

  Wire.begin();
  Wire.setClock(400000);

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(0x75);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  Wire.requestFrom(
    MPU_ADDR,
    (uint8_t)1,
    (uint8_t)true
  );

  if (Wire.available() < 1) {
    return false;
  }

  uint8_t who = Wire.read();

  if (
    who != 0x68 &&
    who != 0x70 &&
    who != 0x72
  ) {
    return false;
  }

  if (!mpuWrite(0x6B, 0x00)) return false;
  if (!mpuWrite(0x1B, 0x08)) return false;
  if (!mpuWrite(0x1A, 0x03)) return false;

  delay(100);

  gyroZOffset =
    measureGyroBias(GYRO_CAL_SAMPLES);

  lastGyroUs = micros();

  return true;
}


void updateGyro() {

  if (!gyroOk) return;

  uint32_t nowUs = micros();

  float dt =
    (nowUs - lastGyroUs) * 1.0e-6f;

  lastGyroUs = nowUs;

  if (dt <= 0.0f || dt > 0.1f) {
    return;
  }

  float rate =
    (readGyroZRaw() - gyroZOffset) /
    GYRO_SCALE;

  if (GYRO_Z_INVERTED) {
    rate = -rate;
  }

  if (fabs(rate) < GYRO_DEADBAND_DPS) {
    rate = 0.0f;
  }

  gyroRateDps = rate;

  gyroHeadingGlobalDeg += rate * dt;
}


// ============================================================
// 18. HEADING REFERENCE
// ============================================================

float activeHeadingDeg() {

  if (gyroOk) {
    return gyroHeadingGlobalDeg - headingZeroDeg;
  }

  return encoderHeadingGlobalDeg -
    headingZeroEncoderDeg;
}


// ============================================================
// 19. ULTRASONIC SENSOR
// ============================================================

float readDistanceCm() {

  digitalWrite(TRIG_PIN, LOW);

  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);

  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration =
    pulseIn(
      ECHO_PIN,
      HIGH,
      ECHO_TIMEOUT_US
    );

  if (duration == 0) {
    return -1.0f;
  }

  return (duration * 0.0343f) / 2.0f;
}


float median3(float a, float b, float c) {

  float t;

  if (a > b) {
    t = a;
    a = b;
    b = t;
  }

  if (b > c) {
    t = b;
    b = c;
    c = t;
  }

  if (a > b) {
    t = a;
    a = b;
    b = t;
  }

  return b;
}


// ============================================================
// 20. ROBOT STATES
// ============================================================

const uint8_t ST_IDLE = 0;
const uint8_t ST_DRIVING = 1;
const uint8_t ST_STOPPED = 2;
const uint8_t ST_FINISHED = 3;
const uint8_t ST_AVOID = 4;
const uint8_t ST_COMPLETE = 5;
const uint8_t ST_FAULT = 6;

uint8_t robotState = ST_IDLE;

uint8_t stateToResumeAfterAvoidance = ST_DRIVING;

uint8_t completedStops = 0;

uint32_t stateStartMs = 0;


// ============================================================
// 21. ACTIVE DRIVE TIMER
// ============================================================

uint32_t activeDriveAccumulatedMs = 0;
uint32_t activeDriveStartedMs = 0;

bool activeDriveTimerRunning = false;


void pauseActiveDriveTimer(uint32_t now) {

  if (activeDriveTimerRunning) {

    activeDriveAccumulatedMs +=
      now - activeDriveStartedMs;

    activeDriveTimerRunning = false;
  }
}


void resumeActiveDriveTimer(uint32_t now) {

  if (!activeDriveTimerRunning) {

    activeDriveStartedMs = now;

    activeDriveTimerRunning = true;
  }
}


uint32_t activeDriveElapsedMs(uint32_t now) {

  return activeDriveAccumulatedMs +
    (
      activeDriveTimerRunning
      ? now - activeDriveStartedMs
      : 0UL
    );
}


// ============================================================
// 22. GLOBAL JOURNEY ODOMETRY
// ============================================================

float journeyDistanceMm = 0.0f;

float journeyGyroZeroDeg = 0.0f;
float journeyEncoderZeroDeg = 0.0f;

float previousJourneyHeadingDeg = 0.0f;


float globalJourneyHeadingDeg() {

  if (gyroOk) {

    return gyroHeadingGlobalDeg -
      journeyGyroZeroDeg;
  }

  return encoderHeadingGlobalDeg -
    journeyEncoderZeroDeg;
}


// ============================================================
// 23. AVOIDANCE PHASES
// ============================================================

const uint8_t LEG_CURVE_OUT = 0;
const uint8_t LEG_PASS = 1;
const uint8_t LEG_CURVE_BACK = 2;
const uint8_t LEG_REALIGN = 3;
const uint8_t LEG_DONE = 4;

const char LEG_NAMES[5][12] = {
  "CURVE_OUT",
  "PASS",
  "CURVE_BACK",
  "REALIGN",
  "DONE"
};

uint8_t leg = LEG_CURVE_OUT;

float legStartRoute = 0.0f;
float legStartOdo = 0.0f;
float legStartLateral = 0.0f;

uint32_t legStartMs = 0;


// ============================================================
// 24. BYPASS ODOMETRY
// ============================================================

float routeMm = 0.0f;
float lateralMm = 0.0f;
float odometerMm = 0.0f;

float previousOdoHeadingDeg = 0.0f;

long odoPreviousTicksL = 0;
long odoPreviousTicksR = 0;


void resetBypassOdometry() {

  routeMm = 0.0f;
  lateralMm = 0.0f;
  odometerMm = 0.0f;

  previousOdoHeadingDeg = 0.0f;

  odoPreviousTicksL = readTicks(ticksL);
  odoPreviousTicksR = readTicks(ticksR);

  headingZeroDeg = gyroHeadingGlobalDeg;
  headingZeroEncoderDeg = encoderHeadingGlobalDeg;
}


void updateBypassOdometry() {

  long currentL = readTicks(ticksL);
  long currentR = readTicks(ticksR);

  float dL =
    (currentL - odoPreviousTicksL) *
    MM_PER_TICK;

  float dR =
    (currentR - odoPreviousTicksR) *
    MM_PER_TICK;

  odoPreviousTicksL = currentL;
  odoPreviousTicksR = currentR;

  float centreDistance =
    0.5f * (dL + dR);

  float headingNow = activeHeadingDeg();

  float midHeadingRad =
    (
      0.5f *
      (previousOdoHeadingDeg + headingNow)
    ) / DEG_PER_RAD;

  routeMm +=
    centreDistance * cos(midHeadingRad);

  lateralMm +=
    centreDistance * sin(midHeadingRad);

  odometerMm += fabs(centreDistance);

  previousOdoHeadingDeg = headingNow;
}


// ============================================================
// 25. WHEEL SPEED MEASUREMENT AND JOURNEY DISTANCE
// ============================================================

void updateWheelSpeeds(float dt) {

  long currentL = readTicks(ticksL);
  long currentR = readTicks(ticksR);

  long deltaL = currentL - previousTicksL;
  long deltaR = currentR - previousTicksR;

  previousTicksL = currentL;
  previousTicksR = currentR;

  float dL = deltaL * MM_PER_TICK;
  float dR = deltaR * MM_PER_TICK;

  float centreDistance =
    0.5f * (dL + dR);

  float encoderDeltaDeg =
    ((dR - dL) / TRACK_WIDTH_MM) *
    DEG_PER_RAD;

  if (!gyroOk) {
    encoderHeadingGlobalDeg += encoderDeltaDeg;
  }

  float headingNow = globalJourneyHeadingDeg();

  float midHeadingRad =
    (
      0.5f *
      (previousJourneyHeadingDeg + headingNow)
    ) / DEG_PER_RAD;

  journeyDistanceMm +=
    centreDistance * cos(midHeadingRad);

  previousJourneyHeadingDeg = headingNow;

  velocityL = dL / dt;
  velocityR = dR / dt;
}


// ============================================================
// 26. NORMAL STRAIGHT PI DRIVE
// ============================================================

void driveStraightEncoderPI(
  float speed,
  float dt
) {

  pwmL = calculatePI(
    speed,
    velocityL,
    integralL,
    dt
  );

  pwmR = calculatePI(
    speed,
    velocityR,
    integralR,
    dt
  );

  driveMotor(
    PIN_PWM_L,
    PIN_DIR_L,
    LEFT_MOTOR_INVERTED,
    pwmL
  );

  driveMotor(
    PIN_PWM_R,
    PIN_DIR_R,
    RIGHT_MOTOR_INVERTED,
    pwmR
  );
}


// ============================================================
// 27. GYRO HEADING DRIVE
// ============================================================

void driveGyroHeading(
  float speed,
  float targetHeading,
  float dt
) {

  float heading = activeHeadingDeg();

  float error =
    targetHeading - heading;

  float requestedCorrection =
    KP_HEAD * error -
    KD_HEAD * gyroRateDps;

  requestedCorrection = constrain(
    requestedCorrection,
    -MAX_HEAD_CORR,
    MAX_HEAD_CORR
  );

  float maxChange =
    MAX_CORR_SLEW_PER_SEC * dt;

  float correctionDelta =
    requestedCorrection -
    smoothedHeadingCorrection;

  smoothedHeadingCorrection += constrain(
    correctionDelta,
    -maxChange,
    maxChange
  );

  // Positive correction = left steering.
  // Negative correction = right steering.

  float targetL =
    max(
      0.0f,
      speed - smoothedHeadingCorrection
    );

  float targetR =
    max(
      0.0f,
      speed + smoothedHeadingCorrection
    );

  pwmL = calculatePI(
    targetL,
    velocityL,
    integralL,
    dt
  );

  pwmR = calculatePI(
    targetR,
    velocityR,
    integralR,
    dt
  );

  driveMotor(
    PIN_PWM_L,
    PIN_DIR_L,
    LEFT_MOTOR_INVERTED,
    pwmL
  );

  driveMotor(
    PIN_PWM_R,
    PIN_DIR_R,
    RIGHT_MOTOR_INVERTED,
    pwmR
  );
}


// ============================================================
// 28. SMOOTH CURVE PROFILE
// ============================================================

float smoothStep(float x) {

  x = constrain(x, 0.0f, 1.0f);

  return x * x * (3.0f - 2.0f * x);
}


// ============================================================
// 29. FINAL REALIGNMENT TARGET
// ============================================================

float rejoinHeadingTarget() {

  return constrain(
    -K_LAT_DEG_PER_MM * lateralMm,
    -MAX_LAT_DEG,
    MAX_LAT_DEG
  );
}


// ============================================================
// 30. BEGIN AVOIDANCE PHASE
// ============================================================

void beginLeg(uint8_t newLeg) {

  leg = newLeg;

  legStartRoute = routeMm;
  legStartOdo = odometerMm;
  legStartLateral = lateralMm;

  legStartMs = millis();

  integralL = 0.0f;
  integralR = 0.0f;

  smoothedHeadingCorrection = 0.0f;

  Serial.print(F("# avoidance phase: "));
  Serial.println(LEG_NAMES[leg]);
}


// ============================================================
// 31. BEGIN AVOIDANCE
// ============================================================

void beginAvoidance() {

  if (
    robotState == ST_AVOID ||
    safetyStopActive
  ) {
    return;
  }

  uint32_t now = millis();

  if (robotState == ST_DRIVING) {
    pauseActiveDriveTimer(now);
  }

  stateToResumeAfterAvoidance = robotState;

  robotState = ST_AVOID;

  stopMotors();

  resetDriveController();

  resetBypassOdometry();

  smoothedHeadingCorrection = 0.0f;

  Serial.println();
  Serial.println(F("# ===== OPTION B AVOIDANCE START ====="));

  Serial.print(F("# heading reference: "));

  Serial.println(
    gyroOk
    ? F("MPU-6050")
    : F("encoder fallback")
  );

  Serial.print(F("# lateral offset: "));
  Serial.println(SIDE_OFFSET_MM, 0);

  Serial.print(F("# straight passing distance: "));
  Serial.println(PASS_MM, 0);

  beginLeg(LEG_CURVE_OUT);
}


// ============================================================
// 32. PHASE COMPLETION CONDITIONS
// ============================================================

bool currentLegComplete() {

  switch (leg) {

    // Finish curve out after reaching the target
    // lateral displacement.
    case LEG_CURVE_OUT:

      return lateralMm <=
        -(SIDE_OFFSET_MM - 40.0f);


    // Finish straight pass after travelling
    // PASS_MM forward.
    case LEG_PASS:

      return (
        routeMm - legStartRoute
      ) >= PASS_MM;


    // Finish return curve when near the original line.
    case LEG_CURVE_BACK:

      return lateralMm >= -NEAR_LINE_MM;


    // Final heading and lateral alignment.
    case LEG_REALIGN:

      return (
        fabs(activeHeadingDeg()) < 3.0f &&
        fabs(lateralMm) < 35.0f
      );


    default:

      return true;
  }
}


// ============================================================
// 33. FINISH AVOIDANCE
// ============================================================

void finishAvoidance() {

  uint32_t now = millis();

  robotState = stateToResumeAfterAvoidance;

  if (robotState == ST_DRIVING) {
    resumeActiveDriveTimer(now);
  }

  obstacleDetected = false;

  for (uint8_t i = 0; i < 3; i++) {
    usBuf[i] = 999.0f;
  }

  usBufferPrimed = false;

  distanceCm = 999.0f;

  resetDriveController();

  smoothedHeadingCorrection = 0.0f;

  lastControlMs = now;

  Serial.println(F("# ===== AVOIDANCE COMPLETE ====="));

  Serial.print(F("# final lateral offset: "));
  Serial.println(lateralMm, 1);

  Serial.print(F("# final heading: "));
  Serial.println(activeHeadingDeg(), 1);

  Serial.println(
    F("# returning to normal straight PI drive")
  );
}


// ============================================================
// 34. OPTION B AVOIDANCE CONTROLLER
// ============================================================

void updateAvoidance(
  uint32_t now,
  float dt
) {

  if (safetyStopActive) {

    stopMotors();

    return;
  }


  // ----------------------------------------------------------
  // CHECK PHASE COMPLETION
  // ----------------------------------------------------------

  if (currentLegComplete()) {

    if (leg == LEG_REALIGN) {

      leg = LEG_DONE;

      finishAvoidance();

      return;
    }

    beginLeg((uint8_t)(leg + 1));

    return;
  }


  float targetHeading = 0.0f;


  // ==========================================================
  // PHASE 1: CURVE OUT
  //
  // Gradually turns right.
  // Gradually straightens as the desired side offset
  // is approached.
  // ==========================================================

  if (leg == LEG_CURVE_OUT) {

    const float targetLateral =
      -(SIDE_OFFSET_MM - 40.0f);

    const float distanceTravelled =
      odometerMm - legStartOdo;

    const float remainingLateral =
      fabs(targetLateral - lateralMm);

    const float rampIn =
      smoothStep(
        distanceTravelled / RAMP_MM
      );

    const float rampOut =
      smoothStep(
        remainingLateral / RAMP_MM
      );

    targetHeading =
      -CURVE_ANGLE_DEG *
      rampIn *
      rampOut;

    targetHeading = constrain(
      targetHeading,
      -CURVE_ANGLE_DEG,
      0.0f
    );
  }


  // ==========================================================
  // PHASE 2: STRAIGHT PASS
  //
  // Holds the robot at zero heading while travelling
  // forward alongside the obstacle.
  // ==========================================================

  else if (leg == LEG_PASS) {

    targetHeading = 0.0f;
  }


  // ==========================================================
  // PHASE 3: CURVE BACK
  //
  // Gradually turns left.
  // Gradually straightens as the original line
  // is approached.
  // ==========================================================

  else if (leg == LEG_CURVE_BACK) {

    const float targetLateral =
      -NEAR_LINE_MM;

    const float distanceTravelled =
      odometerMm - legStartOdo;

    const float remainingLateral =
      targetLateral - lateralMm;

    const float rampIn =
      smoothStep(
        distanceTravelled / RAMP_MM
      );

    const float rampOut =
      smoothStep(
        fabs(remainingLateral) / RAMP_MM
      );

    targetHeading =
      CURVE_ANGLE_DEG *
      rampIn *
      rampOut;

    targetHeading = constrain(
      targetHeading,
      0.0f,
      CURVE_ANGLE_DEG
    );
  }


  // ==========================================================
  // PHASE 4: REALIGN
  //
  // Corrects the remaining lateral displacement.
  // ==========================================================

  else if (leg == LEG_REALIGN) {

    targetHeading = rejoinHeadingTarget();
  }


  // ==========================================================
  // SEND TARGET TO GYRO CONTROLLER
  // ==========================================================

  driveGyroHeading(
    AVOIDANCE_SPEED,
    targetHeading,
    dt
  );
}


// ============================================================
// 35. ACTIVE SPEED
// ============================================================

float getActiveTargetSpeed() {

  if (obstacleDetected) {
    return min(targetSpeed, OBSTACLE_SPEED);
  }

  return targetSpeed;
}


// ============================================================
// 36. OBSTACLE DETECTION AND SAFETY
// ============================================================

void updateObstacleDetection(uint32_t now) {

  if (
    now - lastSensorReadMs <
    SENSOR_INTERVAL_MS
  ) {
    return;
  }

  lastSensorReadMs = now;

  float measured = readDistanceCm();

  if (measured <= 0.0f) {
    measured = 999.0f;
  }

  if (!usBufferPrimed) {

    usBuf[0] = measured;
    usBuf[1] = measured;
    usBuf[2] = measured;

    usIdx = 0;

    usBufferPrimed = true;

  } else {

    usBuf[usIdx] = measured;

    usIdx = (usIdx + 1) % 3;
  }

  distanceCm = median3(
    usBuf[0],
    usBuf[1],
    usBuf[2]
  );


  const bool normalDriving =
    (
      robotState == ST_DRIVING ||
      robotState == ST_FINISHED
    );

  const bool sensorFacesForward =
    normalDriving ||
    (
      robotState == ST_AVOID &&
      leg == LEG_PASS
    );


  if (!sensorFacesForward) {
    return;
  }


  // ----------------------------------------------------------
  // SAFETY STOP
  // ----------------------------------------------------------

  if (
    !safetyStopActive &&
    distanceCm <= SAFETY_STOP_CM
  ) {

    safetyStopActive = true;

    safetyStopStartMs = now;

    safetyStopPausedDriveTimer =
      (robotState == ST_DRIVING);

    if (safetyStopPausedDriveTimer) {
      pauseActiveDriveTimer(now);
    }

    stopMotors();

    integralL = 0.0f;
    integralR = 0.0f;

    velocityL = 0.0f;
    velocityR = 0.0f;

    previousTicksL = readTicks(ticksL);
    previousTicksR = readTicks(ticksR);

    Serial.println(F("# SAFETY STOP"));
  }


  // ----------------------------------------------------------
  // SAFETY RESUME
  // ----------------------------------------------------------

  else if (
    safetyStopActive &&
    distanceCm >= SAFETY_RESUME_CM
  ) {

    safetyStopActive = false;

    if (
      safetyStopPausedDriveTimer &&
      robotState == ST_DRIVING
    ) {
      resumeActiveDriveTimer(now);
    }

    safetyStopPausedDriveTimer = false;

    resetDriveController();

    lastControlMs = now;

    Serial.println(F("# SAFETY STOP CLEARED"));
  }


  if (safetyStopActive) {
    return;
  }


  // ----------------------------------------------------------
  // NORMAL OBSTACLE SLOWDOWN
  // ----------------------------------------------------------

  if (normalDriving) {

    if (
      !obstacleDetected &&
      distanceCm <= OBSTACLE_DETECT_CM
    ) {

      obstacleDetected = true;

      Serial.println(
        F("# OBSTACLE DETECTED - SLOWING")
      );
    }

    else if (
      obstacleDetected &&
      distanceCm >= OBSTACLE_CLEAR_CM
    ) {

      obstacleDetected = false;

      Serial.println(
        F("# PATH CLEAR - NORMAL SPEED")
      );
    }


    // --------------------------------------------------------
    // AVOIDANCE TRIGGER
    // --------------------------------------------------------

    if (
      distanceCm <= AVOIDANCE_TRIGGER_CM
    ) {

      beginAvoidance();
    }
  }
}


// ============================================================
// 37. START SEQUENCE
// ============================================================

void startSequence() {

  stopMotors();

  completedStops = 0;

  safetyStopActive = false;
  safetyStopPausedDriveTimer = false;

  obstacleDetected = false;

  usBufferPrimed = false;

  for (uint8_t i = 0; i < 3; i++) {
    usBuf[i] = 999.0f;
  }

  distanceCm = 999.0f;

  resetDriveController();

  journeyDistanceMm = 0.0f;

  journeyGyroZeroDeg = gyroHeadingGlobalDeg;

  journeyEncoderZeroDeg =
    encoderHeadingGlobalDeg;

  previousJourneyHeadingDeg = 0.0f;

  robotState = ST_DRIVING;

  stateStartMs = millis();

  activeDriveAccumulatedMs = 0;

  activeDriveStartedMs = stateStartMs;

  activeDriveTimerRunning = true;

  lastControlMs = stateStartMs;

  Serial.println(F("# STAGE 7 STARTED"));

  Serial.println(F("# Global journey limit: 3620 mm"));

  Serial.println(
    F("# Three 3-second drive / 1-second stop cycles")
  );

  Serial.println(
    F("# OPTION B: curve out, straight pass, curve back")
  );
}


// ============================================================
// 38. CANCEL SEQUENCE
// ============================================================

void cancelSequence() {

  autoStartArmed = false;

  stopMotors();

  integralL = 0.0f;
  integralR = 0.0f;

  robotState = ST_IDLE;

  activeDriveTimerRunning = false;

  activeDriveAccumulatedMs = 0;

  completedStops = 0;

  safetyStopActive = false;
  safetyStopPausedDriveTimer = false;

  obstacleDetected = false;

  velocityL = 0.0f;
  velocityR = 0.0f;

  smoothedHeadingCorrection = 0.0f;

  Serial.println(
    F("# SEQUENCE CANCELLED - ROBOT STOPPED")
  );
}


// ============================================================
// 39. THREE-STOP SEQUENCE
// ============================================================

void updateSequence(uint32_t now) {

  // ----------------------------------------------------------
  // END ACTIVE DRIVING INTERVAL
  // ----------------------------------------------------------

  if (
    robotState == ST_DRIVING &&
    !safetyStopActive &&
    completedStops < TOTAL_STOPS &&
    activeDriveElapsedMs(now) >= DRIVE_DURATION_MS
  ) {

    pauseActiveDriveTimer(now);

    stopMotors();

    integralL = 0.0f;
    integralR = 0.0f;

    velocityL = 0.0f;
    velocityR = 0.0f;

    completedStops++;

    robotState = ST_STOPPED;

    stateStartMs = now;

    Serial.print(F("# STOP "));
    Serial.print(completedStops);
    Serial.println(F(" OF 3"));

    return;
  }


  // ----------------------------------------------------------
  // END ONE-SECOND STOP
  // ----------------------------------------------------------

  if (
    robotState == ST_STOPPED &&
    now - stateStartMs >= STOP_DURATION_MS
  ) {

    resetDriveController();

    stateStartMs = now;

    if (completedStops < TOTAL_STOPS) {

      robotState = ST_DRIVING;

      activeDriveAccumulatedMs = 0;

      resumeActiveDriveTimer(now);

      Serial.println(
        F("# RESUMING FORWARD MOVEMENT")
      );

    } else {

      robotState = ST_FINISHED;

      activeDriveAccumulatedMs = 0;

      activeDriveTimerRunning = false;

      Serial.println(
        F("# THREE STOPS COMPLETE - CONTINUING STRAIGHT")
      );
    }
  }
}


// ============================================================
// 40. AUTOMATIC START
// ============================================================

void updateAutoStart(uint32_t now) {

  if (
    !autoStartArmed ||
    robotState != ST_IDLE
  ) {
    return;
  }

  if (now - armedAtMs >= AUTOSTART_MS) {

    autoStartArmed = false;

    Serial.println(F("# AUTO START"));

    startSequence();
  }
}


// ============================================================
// 41. SERIAL COMMANDS
// ============================================================

void handleSerial() {

  while (Serial.available()) {

    char c = Serial.read();

    switch (c) {

      case 'w':
      case 'W':

        autoStartArmed = false;

        startSequence();

        break;


      case 'x':
      case 'X':
      case ' ':

        cancelSequence();

        break;


      case '+':
      case '=':

        targetSpeed = min(
          250.0f,
          targetSpeed + 10.0f
        );

        Serial.print(F("# TARGET SPEED: "));
        Serial.println(targetSpeed);

        break;


      case '-':
      case '_':

        targetSpeed = max(
          40.0f,
          targetSpeed - 10.0f
        );

        Serial.print(F("# TARGET SPEED: "));
        Serial.println(targetSpeed);

        break;


      case 'r':
      case 'R':

        noInterrupts();

        ticksL = 0;
        ticksR = 0;

        interrupts();

        resetDriveController();

        Serial.println(F("# ENCODERS RESET"));

        break;


      case 'g':
      case 'G':

        if (
          gyroOk &&
          robotState == ST_IDLE
        ) {

          Serial.println(
            F("# GYRO RECALIBRATION - KEEP ROBOT STILL")
          );

          gyroZOffset =
            measureGyroBias(GYRO_CAL_SAMPLES);

          gyroHeadingGlobalDeg = 0.0f;

          headingZeroDeg = 0.0f;

          lastGyroUs = micros();

          Serial.print(F("# GYRO BIAS: "));
          Serial.println(gyroZOffset, 1);

        } else {

          Serial.println(
            F("# GYRO RECALIBRATION ONLY WHEN IDLE")
          );
        }

        break;


      case 'p':
      case 'P':

        telemetryOn = !telemetryOn;

        Serial.print(F("# TELEMETRY "));

        Serial.println(
          telemetryOn ? F("ON") : F("OFF")
        );

        break;


      default:

        break;
    }
  }
}


// ============================================================
// 42. LED CONTROL
// ============================================================

void updateLeds(uint32_t now) {

  bool green = false;
  bool red = false;
  bool yellow = false;


  if (safetyStopActive) {

    red = true;
    yellow = true;
  }

  else if (robotState == ST_AVOID) {

    yellow = true;
  }

  else if (robotState == ST_STOPPED) {

    red = true;
  }

  else if (robotState == ST_FAULT) {

    red = ((now / 180UL) % 2) == 0;
  }

  else if (robotState == ST_COMPLETE) {

    green = true;
  }

  else if (
    robotState == ST_DRIVING ||
    robotState == ST_FINISHED
  ) {

    green = true;

    if (obstacleDetected) {
      yellow = true;
    }
  }

  else {

    green = ((now / 500UL) % 2) == 0;
  }


  digitalWrite(
    PIN_LED_DRIVE,
    green ? HIGH : LOW
  );

  digitalWrite(
    PIN_LED_STOP,
    red ? HIGH : LOW
  );

  digitalWrite(
    PIN_LED_AVOID,
    yellow ? HIGH : LOW
  );
}


// ============================================================
// 43. TELEMETRY STATE
// ============================================================

void printState() {

  switch (robotState) {

    case ST_IDLE:
      Serial.print(F("IDLE"));
      break;

    case ST_DRIVING:
      Serial.print(F("DRIVING"));
      break;

    case ST_STOPPED:
      Serial.print(F("STOPPED"));
      break;

    case ST_FINISHED:
      Serial.print(F("CONTINUOUS"));
      break;

    case ST_AVOID:
      Serial.print(F("AVOID"));
      break;

    case ST_COMPLETE:
      Serial.print(F("COMPLETE"));
      break;

    case ST_FAULT:
      Serial.print(F("FAULT"));
      break;

    default:
      Serial.print(F("UNKNOWN"));
      break;
  }
}


// ============================================================
// 44. SETUP
// ============================================================

void setup() {

  Serial.begin(115200);


  // Motor pins
  pinMode(PIN_PWM_L, OUTPUT);
  pinMode(PIN_DIR_L, OUTPUT);

  pinMode(PIN_PWM_R, OUTPUT);
  pinMode(PIN_DIR_R, OUTPUT);

  pinMode(PIN_SLEEP_L, OUTPUT);
  pinMode(PIN_SLEEP_R, OUTPUT);

  analogWrite(PIN_PWM_L, 0);
  analogWrite(PIN_PWM_R, 0);

  digitalWrite(PIN_SLEEP_L, HIGH);
  digitalWrite(PIN_SLEEP_R, HIGH);


  // Encoder pins
  pinMode(PIN_ENC_L_A, INPUT);
  pinMode(PIN_ENC_L_B, INPUT);

  pinMode(PIN_ENC_R_A, INPUT);
  pinMode(PIN_ENC_R_B, INPUT);

  attachInterrupt(
    digitalPinToInterrupt(PIN_ENC_L_A),
    isrLeft,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(PIN_ENC_R_A),
    isrRight,
    CHANGE
  );


  // Ultrasonic
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  digitalWrite(TRIG_PIN, LOW);


  // LEDs
  pinMode(PIN_LED_DRIVE, OUTPUT);
  pinMode(PIN_LED_STOP, OUTPUT);
  pinMode(PIN_LED_AVOID, OUTPUT);

  digitalWrite(PIN_LED_DRIVE, HIGH);
  digitalWrite(PIN_LED_STOP, HIGH);
  digitalWrite(PIN_LED_AVOID, HIGH);


  // MPU-6050
  Serial.println();
  Serial.println(F("# TI-RSLK MAX STAGE 7"));

  Serial.println(
    F("# KEEP ROBOT STILL DURING GYRO CALIBRATION")
  );

  gyroOk = initIMU();

  if (gyroOk) {

    Serial.print(F("# MPU-6050 DETECTED - BIAS: "));

    Serial.println(gyroZOffset, 1);

    Serial.println(
      F("# LEFT POSITIVE / RIGHT NEGATIVE")
    );

  } else {

    Serial.println(
      F("# MPU-6050 NOT DETECTED - ENCODER FALLBACK")
    );

    Serial.println(
      F("# CHECK SDA=A4, SCL=A5, VCC AND GND")
    );
  }


  // Initial timing
  uint32_t now = millis();

  lastControlMs = now;
  lastTelemetryMs = now;
  lastSensorReadMs = now;

  armedAtMs = now;


  resetDriveController();


  // Startup information
  Serial.println(
    F("# STRAIGHT PI: KP=0.20 KI=0.50 BASE_PWM=65")
  );

  Serial.print(F("# COUNTS PER REV: "));
  Serial.println(COUNTS_PER_REV, 1);

  Serial.print(F("# JOURNEY LIMIT: "));
  Serial.println(JOURNEY_LIMIT_MM, 0);

  Serial.println(F("# OPTION B AVOIDANCE"));

  Serial.print(F("# CURVE ANGLE: "));
  Serial.println(CURVE_ANGLE_DEG, 1);

  Serial.print(F("# RAMP: "));
  Serial.println(RAMP_MM, 1);

  Serial.print(F("# SIDE OFFSET: "));
  Serial.println(SIDE_OFFSET_MM, 1);

  Serial.print(F("# PASS DISTANCE: "));
  Serial.println(PASS_MM, 1);

  Serial.print(F("# NEAR LINE: "));
  Serial.println(NEAR_LINE_MM, 1);

  Serial.println(
    F("# COMMANDS: w=start x=stop +/-=speed r=reset g=gyro p=telemetry")
  );

  Serial.print(F("# AUTO START IN "));
  Serial.print(AUTOSTART_MS / 1000UL);
  Serial.println(F(" SECONDS"));
}


// ============================================================
// 45. MAIN LOOP
// ============================================================

void loop() {

  // Serial commands
  handleSerial();


  // Update gyro continuously
  updateGyro();


  uint32_t now = millis();


  // Automatic start
  updateAutoStart(now);


  // Ultrasonic sensor
  updateObstacleDetection(now);


  // ==========================================================
  // CONTROL LOOP
  // ==========================================================

  if (
    now - lastControlMs >=
    CONTROL_INTERVAL_MS
  ) {

    float dt =
      (now - lastControlMs) / 1000.0f;

    lastControlMs = now;

    if (dt <= 0.0f) {
      dt = CONTROL_INTERVAL_MS / 1000.0f;
    }


    // Update encoder speeds and global journey distance.
    updateWheelSpeeds(dt);


    // --------------------------------------------------------
    // GLOBAL JOURNEY LIMIT
    // --------------------------------------------------------

    if (
      robotState != ST_IDLE &&
      robotState != ST_COMPLETE &&
      robotState != ST_FAULT &&
      journeyDistanceMm >= JOURNEY_LIMIT_MM
    ) {

      stopMotors();

      robotState = ST_COMPLETE;

      activeDriveTimerRunning = false;

      autoStartArmed = false;

      Serial.println(
        F("# FINISH: 3620 MM JOURNEY LIMIT REACHED")
      );
    }


    // --------------------------------------------------------
    // AVOIDANCE CONTROL
    // --------------------------------------------------------

    if (robotState == ST_AVOID) {

      updateBypassOdometry();

      updateAvoidance(now, dt);
    }


    // --------------------------------------------------------
    // NORMAL STRAIGHT PI CONTROL
    // --------------------------------------------------------

    else if (
      robotState == ST_DRIVING ||
      robotState == ST_FINISHED
    ) {

      if (!safetyStopActive) {

        driveStraightEncoderPI(
          getActiveTargetSpeed(),
          dt
        );

      } else {

        stopMotors();
      }
    }


    // --------------------------------------------------------
    // OTHER STATES
    // --------------------------------------------------------

    else {

      stopMotors();
    }
  }


  // ==========================================================
  // SCHEDULED STOP SEQUENCE
  // ==========================================================

  now = millis();

  updateSequence(now);


  // ==========================================================
  // LEDS
  // ==========================================================

  updateLeds(now);


  // ==========================================================
  // TELEMETRY
  // ==========================================================

  if (
    telemetryOn &&
    now - lastTelemetryMs >=
    TELEMETRY_INTERVAL_MS
  ) {

    lastTelemetryMs = now;


    Serial.print(F("STATE,"));
    printState();


    Serial.print(F(",PHASE,"));

    Serial.print(
      robotState == ST_AVOID
      ? LEG_NAMES[leg]
      : "-"
    );


    Serial.print(F(",DIST_CM,"));

    if (distanceCm > 400.0f) {
      Serial.print(F("none"));
    } else {
      Serial.print(distanceCm, 1);
    }


    Serial.print(F(",HEAD,"));
    Serial.print(activeHeadingDeg(), 1);


    Serial.print(F(",JOURNEY_MM,"));
    Serial.print(journeyDistanceMm, 0);


    Serial.print(F(",ROUTE,"));
    Serial.print(routeMm, 0);


    Serial.print(F(",LAT,"));
    Serial.print(lateralMm, 0);


    Serial.print(F(",VL,"));
    Serial.print(velocityL, 1);


    Serial.print(F(",VR,"));
    Serial.print(velocityR, 1);


    Serial.print(F(",PWM_L,"));
    Serial.print(pwmL);


    Serial.print(F(",PWM_R,"));
    Serial.print(pwmR);


    Serial.print(F(",CORR,"));
    Serial.print(smoothedHeadingCorrection, 1);


    Serial.print(F(",STOPS,"));
    Serial.print(completedStops);


    Serial.print(F(",GYRO,"));
    Serial.println(gyroOk ? 1 : 0);
  }
}
