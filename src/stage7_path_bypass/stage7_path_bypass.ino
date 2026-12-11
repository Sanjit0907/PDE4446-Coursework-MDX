
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ############################################################
// ##                    QUICK SETTINGS                      ##
// ##   Change these two numbers, upload, done. Nothing else ##
// ##   in the sketch needs touching.                        ##
// ############################################################

// Total distance the robot drives, start mark to stop line, in mm.
// 3620 = 3.62 m. The robot brakes smoothly and stops on this mark.
#define ROUTE_LENGTH_MM     3620

// Normal straight-line speed, in mm/s.
//   150 = calm     200 = steady     250 = tested best (~23 s run)
//   280 = upper limit  (above this the weaker left motor runs out of PWM
//                       and the line holding gets noticeably worse)
// Slowing down for the obstacle and the bypass itself stay at their
// tested speeds (130 / 140 mm/s), or this speed if it is lower.
#define CRUISE_SPEED_MMPS   250

// ############################################################

// ============================================================
// TI-RSLK MAX - STAGE 7 - PLANNED-PATH OBSTACLE BYPASS
//
// Normal driving: Encoder PI  (unchanged)
// Avoidance:      a smooth path around the obstacle is PLANNED at the
//                 moment it is confirmed, then TRACKED.
//
// Gyro convention verified by user:
// LEFT rotation  = positive heading
// RIGHT rotation = negative heading
//
// Three scheduled stops:
// 3 seconds driving + 1 second stopped, repeated 3 times.
//
// Route length and cruise speed: see QUICK SETTINGS below
//
// ------------------------------------------------------------
// WHAT CHANGED FROM OPTION B, AND WHY
//
// Option B chained four phases: "turn until the lateral offset reaches
// X, then hold, then turn until within Y of the line, then realign".
// Simulating it exactly as written showed three problems:
//
//  1. SPEED SURGE AT EVERY PHASE CHANGE. beginLeg() zeroed the wheel
//     integrals, so the PI output fell back to BASE_PWM = 65. That value
//     suits ~120 mm/s, but at 70 mm/s it is far too much, and the
//     stronger right motor surges further than the left. Every phase
//     boundary kicked the robot sideways for about a second.
//
//  2. THE CURVE WAS TOO SLOW. The heading loop (KP 1.2, +/-25 mm/s,
//     70 mm/s/s slew) reached only ~34 deg of the 40 asked for, taking
//     4 s to get there, so the robot was still close to the obstacle's
//     corner when it reached it.
//
//  3. OVERSHOOT AT EVERY PHASE EXIT. Each phase ended on a lateral
//     threshold while the heading was still lagging, so the robot sailed
//     past each one: the replay ended 1375 mm and 17 s after detection,
//     still pointing 3 deg off.
//
// This version replaces "turn until" with "follow this path":
//   - a path is planned from the MEASURED distance, the obstacle size,
//     and the direction the robot is pointing when it sees it
//   - every point along it has a defined target position, so there is no
//     phase boundary to overshoot
//   - the path's own curvature is fed forward, so the robot turns as the
//     path bends instead of waiting for an error to build up
//   - the gyro closes a yaw-RATE loop, so the turn the robot actually
//     makes matches the one asked for
//   - the wheel integrals are carried through the whole manoeuvre and
//     handed over "bumplessly" at both ends - no speed jumps
//
// TESTED BEFORE DELIVERY, two ways:
//  - control-law simulation, 23 cases (slow/fast wheels, 20% motor
//    error, gyro scale +/-3%, noise, late/early detection, the cone,
//    robot already off-line or angled, all of those at once)
//  - THIS EXACT FILE run unmodified against a physics model of the
//    robot (simulated PWM, encoders, I2C gyro, ultrasonic ray-cast),
//    head to head with Option B, 11 scenarios
// In every case it cleared the obstacle and rejoined within 0.3 mm and
// 0.7 deg. Those figures come from a MODEL with assumed dimensions - see
// ROBOT_RADIUS_MM and SENSOR_AHEAD_MM, which must be measured.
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
// 720 = the THEORETICAL value for these motors: 120:1 gearbox x 12-count
// encoder, counted on both edges of one channel = 3 x 120 x 2.
// Confirmed by a real run on 11 Dec: at 657 the robot stopped 33 cm short of
// 3620 mm, and 657 x 3620 / 3290 = 723. (607 and 657 both came from
// measurements taken while the Arduino was browning out on the 9 V battery
// and dropping encoder counts.) TRACK_WIDTH_MM = 148 was measured at 720.
const float COUNTS_PER_REV = 720.0f;
const float TRACK_WIDTH_MM = 148.0f;

const float JOURNEY_LIMIT_MM = (float)ROUTE_LENGTH_MM;   // set in QUICK SETTINGS at the top

const float MM_PER_TICK =
  (PI * WHEEL_DIAMETER_MM) / COUNTS_PER_REV;

const float DEG_PER_RAD = 57.2957795f;


// ============================================================
// 4. NORMAL STRAIGHT-DRIVING PI CONTROLLER
// ============================================================

float KP = 0.20f;
float KI = 0.50f;

// Raised from 120 (the run took ~38 s) to 200, then 250 after the second
// test run. 300 was tested too: it runs the weaker left motor to 134/150 PWM
// and halves the line-holding accuracy, so 250 is the limit for now.
float targetSpeed = (float)CRUISE_SPEED_MMPS;          // set in QUICK SETTINGS at the top

// NO LONGER USED: replaced by the speed-scaled feedforward in section 15b,
// because a fixed 65 suits only ~120 mm/s (too much at 100, too little at 200).
const float BASE_PWM = 65.0f;
const int PWM_MIN = 0;
const int PWM_MAX = 150;

const float INTEGRAL_LIMIT = 60.0f;


// ============================================================
// 5. OBSTACLE SPEED
// ============================================================

// Both raised. Still half of normal speed, so the required
// "reduce the speed" stays clearly visible.
const float OBSTACLE_SPEED  = min(130.0f, (float)CRUISE_SPEED_MMPS);
const float AVOIDANCE_SPEED = min(140.0f, (float)CRUISE_SPEED_MMPS);


// ============================================================
// 6. BYPASS PATH - PLANNED, NOT CHAINED
// ============================================================

// When the obstacle is confirmed, a path around it is PLANNED from the
// measured distance and the sizes below. The robot then tracks that path.
//
// Shape: lane change OUT, straight PASS, lane change BACK. Each lane change
// is a "smootherstep" curve, 6s^5 - 15s^4 + 10s^3, which has zero slope AND
// zero curvature at both ends - so the robot eases into and out of every
// turn and the wheel speeds never jump.

// ---- MEASURE THESE ON YOUR ROBOT ----
// The TI-RSLK MAX is the round Romi chassis, ~165 mm across, with the
// wheel axle through the centre. If anything (breadboard, Arduino, wires)
// sticks out past the round body, measure to that instead.
const float ROBOT_RADIUS_MM = 80.0f;   // MEASURED: axle centre to furthest point on the left
const float SENSOR_AHEAD_MM = 85.0f;   // MEASURED: axle centre to the face of the HC-SR04

// ---- THE OBSTACLE ----
// Tissue box: 100 x 100.   Coursework cone: 130 x 130.
const float OBSTACLE_WIDTH_MM = 100.0f;   // across the robot's path
const float OBSTACLE_DEPTH_MM = 100.0f;   // along the robot's path

// The breadboard sticks out past the round chassis at the BACK. The planner
// checks its two rear corners as well as the round body. (During the return
// arc the robot turns left, which swings the rear AWAY from the obstacle, so
// in practice this does not change the plan - but it is checked, not assumed.)
const float REAR_OVERHANG_MM         = 40.0f;  // beyond the round body
const float BREADBOARD_HALF_WIDTH_MM = 40.0f;  // half its width

// ---- THE TWO GAPS - live-tunable over serial (see TRIAL-AND-ERROR below) ----
// SIDE gap: air between the robot and the obstacle while passing it.
float CLEARANCE_MM = 65.0f;
// CORNER gap: air kept from the obstacle's FAR corner as the robot curves
// back in. Smaller lets the return start sooner, so the robot rejoins the line
// closer behind the obstacle. It can be smaller than the side gap because the
// robot is moving AWAY from that corner when it is closest to it.
// Set back up to 65 after the test video: the real robot passed the far corner
// much closer than planned. Do not lower it until the distance check at the
// end of a run (see FINISH below) confirms COUNTS_PER_REV.
float CLEARANCE_BACK_MM = 65.0f;

// An ultrasonic measures DISTANCE, not direction: the obstacle could be
// anywhere across the beam. The HC-SR04's useful beam is roughly +/-15 deg.
// The planner assumes the obstacle sits ON THE ROUTE LINE (that is how the
// course is set), limited to where the beam could actually see it.
const float BEAM_HALF_ANGLE_DEG = 15.0f;

// After passing, steer back onto the ORIGINAL route line - but only if the
// robot is within this of it. Further off than that, the drift estimate is
// not trusted, and it returns to the line it was on instead.
const float RETURN_TO_ROUTE_MAX_MM = 100.0f;

// Length of the two lane changes. The planner chooses the LONGEST (gentlest)
// out-curve between these two that still clears the obstacle, so a late
// detection automatically gets a sharper swerve and an early one a gentler.
const float OUT_CURVE_MAX_MM = 420.0f;
const float OUT_CURVE_MIN_MM = 240.0f;

// Length of the RETURN arc - live-tunable. Shorter = sharper turn back and an
// earlier rejoin. Below about 260 the inner wheel drops under 20 mm/s and
// the tracking starts to suffer, so it is limited to 240 minimum.
float BACK_CURVE_MM = 300.0f;

// The bypass ends once the robot is back on its line within these, and
// hands over to the straight drive, whose LINE HOLD (gyro heading + sideways
// error) removes what is left at full speed. Tighter values (8 mm / 0.7 deg)
// kept the robot creeping at bypass speed for up to 1.7 s extra.
const float FINISH_LATERAL_MM  = 15.0f;
const float FINISH_HEADING_DEG = 2.5f;
const float FINISH_EXTRA_MM    = 400.0f;  // stop trying to converge after this

// ============================================================
// 7. PATH TRACKING CONTROLLER
// ============================================================

// Four layers, from the outside in:
//
//  1. CURVATURE FEEDFORWARD. The path's own curvature says how hard to turn
//     before any error exists. This is what removes the lag.
//  2. CROSS-TRACK -> HEADING. Sideways error from the path bends the heading
//     target back towards it (the Stanley steering law).
//  3. HEADING -> TURN RATE.
//  4. TURN RATE -> WHEELS, closed on the GYRO's measured rate, so the turn
//     the robot actually makes matches the turn asked for.

const float K_CROSSTRACK    = 0.8f;   // Stanley gain
const float CROSSTRACK_SOFT = 20.0f;  // mm/s, keeps the law sane at low speed
// Raised from 2.0 after testing: at 2.0 the robot reached the line still
// pointing ~3 deg left from the return arc, and spent ~120 mm straightening
// up AFTER rejoining. At 4.0 that tail is ~20-50 mm. Tested working from
// 2 to 6; above 4 it starts to wobble slightly on the straight pass.
const float K_HEADING       = 4.0f;   // per second
// The gyro rate loop. Simulation: 0.4 and below is smooth; 0.8 makes the
// wheel targets chatter between extremes every 100 ms. Do not raise it.
const float K_YAW_RATE      = 0.25f;
const float CURVATURE_PREVIEW_S  = 0.30f; // looks ahead to cover wheel lag
const float INNER_WHEEL_MIN_FRAC = 0.15f; // inner wheel never below 15% speed


// ---- LINE HOLD, for normal straight driving ----
// Your original straight drive held both wheels at the same SPEED, which keeps
// the robot straight-ish but cannot notice that it has drifted, or correct the
// small kick every time it pulls away from a stop. This adds a GENTLE pull
// back onto the original route line, using the same fused heading as the
// bypass. It is deliberately soft: at most a 4 deg lean, at most 40 mm/s
// between the wheels. Set LINE_HOLD = false to get your original drive back.
const bool  LINE_HOLD          = true;
const float HOLD_K_HEADING     = 1.5f;   // per second
const float HOLD_K_CROSSTRACK  = 0.3f;   // how hard sideways error is pulled in
const float HOLD_MAX_LEAN_DEG  = 4.0f;
const float HOLD_MAX_DV        = 40.0f;  // mm/s

// PULL-AWAY LIMIT: the wheel target is never more than this above the robot's
// ACTUAL speed. Without it, pulling away from a stop asks for the full 200 mm/s
// at once, the PI fires its whole proportional term, and the robot surges past
// 200 and kicks sideways. With it, the target rises with the robot. Costs well
// under 0.2 s per pull-away.
const float PULLAWAY_LEAD_MMPS = 100.0f;

// SMOOTH BRAKING. Every slow-down and every stop now follows a controlled
// deceleration, instead of cutting the motors at full speed and letting the
// DRV8838 short the windings - which is what gave the jerk.
//   700 mm/s^2 takes 250 mm/s to rest in 0.36 s, over 45 mm.
// Higher = sharper but slightly quicker; lower = gentler but slower.
const float BRAKE_DECEL_MMPS2 = 700.0f;
// The wheels lag their target slightly, so each stop ramp is timed to finish
// this early - otherwise the motors are still cut at ~100 mm/s.
const float BRAKE_LEAD_S      = 0.20f;

// ---- HEADING FUSION ----
// A complementary filter: the GYRO supplies fast changes, the ENCODERS the
// slow absolute reference. Needed because the gyro's 0.3 deg/s deadband
// hides slow rotation entirely - a 0.5 mm/s wheel mismatch turns the robot
// 0.19 deg/s, which the gyro never sees but adds up to ~4 deg in 20 s. That
// would put the "original line" in the wrong place. The encoders see it.
// Set to 0 for gyro only.
const float HEADING_FUSION_TC_S = 0.0f;   // 0 = heading from the gyro alone (encoders only if the
                                         // gyro is missing). Was 2 s: the wheels then owned the
                                         // heading, so a 0.5% wheel-size difference bent the line
                                         // ~19 cm without the heading ever seeing it. Gyro bias is
                                         // re-learnt at every stop instead.

float targetL = 0.0f, targetR = 0.0f;   // telemetry

float lastDv  = 0.0f;
float lastPathY = 0.0f;

// ============================================================
// 8. ULTRASONIC SETTINGS
// ============================================================

const uint32_t ECHO_TIMEOUT_US = 25000UL;

const uint32_t SENSOR_INTERVAL_MS = 100;

// Slow zone shortened from 70 cm: at 130 mm/s, creeping from 70 cm to the
// 33 cm trigger took ~3 s. From 50 cm it is ~1.3 s and still clearly visible.
const float OBSTACLE_DETECT_CM = 50.0f;
const float OBSTACLE_CLEAR_CM = 60.0f;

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
// 15b. PI WITH SPEED-SCALED FEEDFORWARD
// ============================================================

// Speed feedforward for BOTH wheel loops (straight drive and bypass):
//   pwm = FF_OFFSET + FF_SLOPE * target_speed
// The straight loop's fixed BASE_PWM = 65 suits ~120 mm/s but is far too
// high at 70, and it gives both wheels the same base however different
// their targets - so a requested speed DIFFERENCE only appears as fast as
// the integrator can build it. Scaling with the target makes it immediate.
// These need not be exact; the integrators absorb the rest.
const float FF_OFFSET = 8.0f;
const float FF_SLOPE  = 0.28f;

// What each motor needs ON TOP of the feedforward, learnt during steady
// cruising: the left motor's extra friction shows up here. Carried into
// the bypass, so it starts knowing about the asymmetry.
//
// SEEDED FROM YOUR MEASUREMENT: at 109 mm/s the wheels needed PWM 51 (left)
// and 33 (right). The feedforward predicts 8 + 0.28 x 109 = 38.5, so the left
// motor needs about +12 and the right about -5. These refine themselves while
// the robot cruises; the seeds just make the very first pull-away right.
// Seeds set to HALF those values: they were measured while the Arduino was
// browning out, so the true asymmetry may be smaller. Half is within ~2 deg
// on the first pull-away either way, and the robot learns the rest.
float learnedOffsetL = 6.0f, learnedOffsetR = -3.0f;

// PI with a SPEED-SCALED feedforward, used by BOTH the straight drive and the
// bypass. Same structure and anti-windup as your calculatePI(); only the base
// term differs: FF_OFFSET + FF_SLOPE x target + the learnt motor offset,
// instead of a fixed BASE_PWM = 65 that only suits ~120 mm/s.
int calculatePIff(
  float target,
  float measured,
  float &integral,
  float dt,
  float learned
) {

  if (target < 1.0f) {
    integral = 0.0f;
    return 0;
  }

  float error = target - measured;

  float candidateIntegral = constrain(
    integral + KI * error * dt,
    -INTEGRAL_LIMIT,
    INTEGRAL_LIMIT
  );

  // The learnt per-motor offset sits in the FEEDFORWARD, not the integral,
  // so it survives every stop (the integrals are zeroed at each one) and the
  // robot pulls away with the right drive on each wheel from the first step.
  float output =
    FF_OFFSET + FF_SLOPE * target + learned +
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

const float GYRO_DEADBAND_DPS = 0.05f;   // was 0.30: slow drift (~0.2-0.5 deg/s) was zeroed out.
                                        // Safe now because the bias is re-measured at every stop.
const float GYRO_BIAS_TRACK_RATE = 0.01f; // per gyro sample while parked at a stop
bool robotParkedAtStop();               // defined after the robot states

const int GYRO_CAL_SAMPLES = 500;

float gyroZOffset = 0.0f;

bool gyroOk = false;

uint32_t lastGyroUs = 0;

float gyroRateDps = 0.0f;

float gyroHeadingGlobalDeg = 0.0f;

float encoderHeadingGlobalDeg = 0.0f;

// Fused heading, gyro + encoders. See HEADING_FUSION_TC_S.
float fusedHeadingGlobalDeg = 0.0f;
float prevGyroForFusionDeg = 0.0f;
float bypassTurnGyro = 0.0f, bypassTurnEnc = 0.0f;   // calibration cross-check


// ============================================================
// 17. MPU-6050 LOW-LEVEL FUNCTIONS
// ============================================================

bool mpuWrite(uint8_t reg, uint8_t val) {

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(reg);
  Wire.write(val);

  return Wire.endTransmission(true) == 0;
}


int16_t lastGoodGyroRaw = 0;
uint16_t gyroReadFailures = 0;

int16_t readGyroZRaw() {

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(0x47);

  if (Wire.endTransmission(false) != 0) {
    gyroReadFailures++;
    return lastGoodGyroRaw;
  }

  Wire.requestFrom(
    MPU_ADDR,
    (uint8_t)2,
    (uint8_t)true
  );

  if (Wire.available() < 2) {
    gyroReadFailures++;
    return lastGoodGyroRaw;
  }

  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();

  lastGoodGyroRaw = (int16_t)(
    ((uint16_t)hi << 8) | lo
  );
  return lastGoodGyroRaw;
}


int16_t gyroCalSpread = 0;   // max - min raw reading during the last calibration

float measureGyroBias(int samples) {

  long sum = 0;
  int16_t lo = 32767, hi = -32768;

  for (int i = 0; i < samples; i++) {

    int16_t r = readGyroZRaw();
    sum += r;
    if (r < lo) lo = r;
    if (r > hi) hi = r;

    delay(2);
  }

  gyroCalSpread = hi - lo;
  return (float)sum / (float)samples;
}

// A still MPU-6050 at this range wobbles by ~10-30 counts. A hand on the
// robot, a press of the reset button or a nudge shows up as hundreds.
const int16_t GYRO_STILL_SPREAD = 150;     // counts (about 2.3 deg/s); the spread is printed
                                           // so you can see what your still robot gives
const uint32_t GYRO_ZERO_BEFORE_START_MS = 1500UL;

// Free the I2C bus if the MPU was left mid-transfer by an Arduino reset
// (the MPU is not reset with the Arduino, and can hold SDA low).
void recoverI2CBus() {
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
  delayMicroseconds(10);
  if (digitalRead(SDA) == HIGH) return;
  pinMode(SCL, OUTPUT);
  for (int i = 0; i < 9 && digitalRead(SDA) == LOW; i++) {
    digitalWrite(SCL, LOW);  delayMicroseconds(10);
    digitalWrite(SCL, HIGH); delayMicroseconds(10);
  }
  pinMode(SCL, INPUT_PULLUP);
}


bool initIMU() {

  recoverI2CBus();
  Wire.begin();
  Wire.setClock(400000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);   // a stuck bus can no longer freeze the sketch
#endif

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

  // Full MPU reset: the Arduino reset button does not reset the MPU, so it
  // would otherwise keep whatever state the last run left it in.
  mpuWrite(0x6B, 0x80);
  delay(100);
  if (!mpuWrite(0x6B, 0x01)) return false;   // wake, gyro X clock (more stable)
  delay(50);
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

  // Robot parked at a stop: it is truly not rotating, so whatever the gyro
  // reads now is bias. Re-learn it a little each sample, and don't let it
  // integrate into the heading.
  if (robotParkedAtStop()) {
    gyroZOffset += GYRO_BIAS_TRACK_RATE * (readGyroZRaw() - gyroZOffset);
    rate = 0.0f;
  }

  if (fabs(rate) < GYRO_DEADBAND_DPS) {
    rate = 0.0f;
  }

  gyroRateDps = rate;

  gyroHeadingGlobalDeg += rate * dt;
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

bool robotParkedAtStop() {
  // Wheels have to have been still for 300 ms: the robot rolls and rocks
  // for a moment after the motors cut, and that motion is not bias.
  static long lastL = 0, lastR = 0;
  static uint32_t stillSinceMs = 0;
  noInterrupts(); long l = ticksL, r = ticksR; interrupts();
  const uint32_t now = millis();
  if (l != lastL || r != lastR || robotState != ST_STOPPED) { lastL = l; lastR = r; stillSinceMs = now; }
  return robotState == ST_STOPPED && (now - stateStartMs) > 400UL && (now - stillSinceMs) > 300UL;
}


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

// The robot's position relative to the START of the run:
//   x = journeyDistanceMm   along the original route
//   y = journeyLateralMm    sideways from it, POSITIVE = LEFT
// The bypass is planned and tracked in these coordinates, which is what
// makes "return to the ORIGINAL path" literal: it returns to y = 0.

float journeyDistanceMm = 0.0f;
float journeyLateralMm  = 0.0f;

float journeyHeadingZeroDeg = 0.0f;
float previousJourneyHeadingDeg = 0.0f;


float globalJourneyHeadingDeg() {

  return fusedHeadingGlobalDeg - journeyHeadingZeroDeg;
}

// ============================================================
// 23. AVOIDANCE PHASES
// ============================================================

// These are now just LABELS for where on the path the robot is, used for
// the LEDs, the telemetry and the safety logic. Nothing waits for them to
// "finish", so there is no phase exit to overshoot.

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

// ============================================================
// 24. PATH PLANNING
// ============================================================

// The planned path, in journey coordinates. x is measured from where the
// robot's AXLE was when the bypass began.

float bypassStartX = 0.0f;    // journey position where the bypass began
float bypassStartY = 0.0f;
float bypassStartHeading = 0.0f;
float pathY0 = 0.0f;          // always 0: the line the robot was on
float pathYReturn = 0.0f;     // where it rejoins: the route line, if near
float obsCentreY = 0.0f;      // where the obstacle is assumed to be
float pathYPass = 0.0f;       // lateral while passing the obstacle
float pathL1 = 0.0f;          // length of the out-curve
float pathX1 = 0.0f;          // out-curve ends
float pathX2 = 0.0f;          // back-curve starts
float pathL3 = 0.0f;          // length of the back-curve
float pathX3 = 0.0f;          // back on the original line

float obsNear = 0.0f;         // obstacle position, same coordinates
float obsFar = 0.0f;
float obsEdge = 0.0f;         // its right-hand face
bool  pathSqueezed = false;


// Smootherstep and its first two derivatives.
float smootherStep(float s) {
  s = constrain(s, 0.0f, 1.0f);
  return s * s * s * (s * (6.0f * s - 15.0f) + 10.0f);
}

float smootherD1(float s) {
  s = constrain(s, 0.0f, 1.0f);
  return 30.0f * s * s * (1.0f - s) * (1.0f - s);
}

float smootherD2(float s) {
  s = constrain(s, 0.0f, 1.0f);
  return 60.0f * s * (1.0f - s) * (1.0f - 2.0f * s);
}


// Which part of the path x falls in:  y = base + rise * smootherStep(u)
void pathSegment(float x, float &base, float &rise, float &u, float &len) {

  if (x <= pathX1) {
    base = pathY0;    rise = pathYPass - pathY0; len = pathL1; u = x / pathL1;
  } else if (x <= pathX2) {
    base = pathYPass; rise = 0.0f;               len = 1.0f;   u = 0.0f;
  } else if (x <= pathX3) {
    base = pathYPass; rise = pathYReturn - pathYPass; len = pathL3; u = (x - pathX2) / pathL3;
  } else {
    base = pathYReturn; rise = 0.0f;             len = 1.0f;   u = 0.0f;
  }
}

float pathY(float x) {
  float b, r, u, L; pathSegment(x, b, r, u, L);
  return b + r * smootherStep(u);
}

float pathSlope(float x) {
  float b, r, u, L; pathSegment(x, b, r, u, L);
  return r * smootherD1(u) / L;
}

float pathCurvature(float x) {
  float b, r, u, L; pathSegment(x, b, r, u, L);
  const float yp  = r * smootherD1(u) / L;
  const float ypp = r * smootherD2(u) / (L * L);
  const float k = 1.0f + yp * yp;
  return ypp / (k * sqrt(k));                 // 1/mm, positive = bending left
}


// Shortest distance from a point to the obstacle's footprint.
float distToObstacle(float x, float y) {
  const float dx = max(max(obsNear - x, 0.0f), x - obsFar);
  const float dy = max(max(obsEdge - y, 0.0f), y - (obsEdge + OBSTACLE_WIDTH_MM));
  return sqrt(dx * dx + dy * dy);
}

// Does the robot stay clear of the obstacle between xs and xe?
//   needCentre = required distance from the AXLE CENTRE. The body is round,
//                so the air gap is this minus ROBOT_RADIUS_MM, whichever
//                way the robot points.
//   The breadboard's two rear corners must keep the same air gap.
bool pathClears(float xs, float xe, float needCentre) {

  const float gap  = needCentre - ROBOT_RADIUS_MM;
  const float back = ROBOT_RADIUS_MM + REAR_OVERHANG_MM;

  for (uint8_t i = 0; i <= 24; i++) {
    const float x = xs + (xe - xs) * i / 24.0f;
    const float y = pathY(x);
    if (distToObstacle(x, y) < needCentre) return false;

    const float h = atan(pathSlope(x));
    const float c = cos(h), s = sin(h);
    const float bx = x - back * c, by = y - back * s;
    if (distToObstacle(bx - BREADBOARD_HALF_WIDTH_MM * s,
                       by + BREADBOARD_HALF_WIDTH_MM * c) < gap) return false;
    if (distToObstacle(bx + BREADBOARD_HALF_WIDTH_MM * s,
                       by - BREADBOARD_HALF_WIDTH_MM * c) < gap) return false;
  }
  return true;
}


// Called once, the moment the obstacle is confirmed.
void planBypass(float measuredCm) {

  // WHERE IS THE OBSTACLE?  The sensor says how far, not which direction:
  // it is somewhere across the beam, centred on where the robot points.
  const float reach = SENSOR_AHEAD_MM + measuredCm * 10.0f;
  const float h0 = bypassStartHeading / DEG_PER_RAD;
  const float rayY = reach * sin(h0);
  const float beamHalf = reach * tan(BEAM_HALF_ANGLE_DEG / DEG_PER_RAD);

  // It was placed on the route line. In this frame the route line is at
  // -bypassStartY. Take that, limited to what the beam could actually see.
  // If the robot has drifted left, this correctly puts the obstacle to its
  // RIGHT - the side it is about to pass on.
  const float routeLineY = -bypassStartY;
  obsCentreY = constrain(routeLineY, rayY - beamHalf, rayY + beamHalf);

  obsNear = reach * cos(h0);
  obsFar  = obsNear + OBSTACLE_DEPTH_MM;

  obsEdge   = obsCentreY - OBSTACLE_WIDTH_MM * 0.5f;

  // Rejoin the route line itself if it is close; otherwise the robot's own.
  pathYReturn = (fabs(routeLineY) <= RETURN_TO_ROUTE_MAX_MM) ? routeLineY : 0.0f;
  pathYPass = obsEdge - ROBOT_RADIUS_MM - CLEARANCE_MM;
  pathL3    = BACK_CURVE_MM;

  // Gentlest out-curve that clears. The out-curve is allowed to come 20 mm
  // inside the clearance at the near corner, because tracking it cuts
  // slightly OUTWARD there, which adds gap back.
  pathSqueezed = true;
  for (float L = OUT_CURVE_MAX_MM; L >= OUT_CURVE_MIN_MM; L -= 20.0f) {
    pathL1 = L; pathX1 = L; pathX2 = L; pathX3 = L + pathL3;
    if (pathClears(0.0f, L, ROBOT_RADIUS_MM + CLEARANCE_MM - 20.0f)) {
      pathSqueezed = false;
      break;
    }
  }
  if (pathSqueezed) pathL1 = OUT_CURVE_MIN_MM;
  pathX1 = pathL1;

  // Earliest start of the back-curve that keeps the FULL clearance around
  // the obstacle's far corner. The round body means the robot can start
  // curving in as soon as the geometry allows, with no rear overhang to wait
  // for - which is why this is shorter than a rectangular-robot rule.
  pathX2 = pathX1;
  for (uint8_t i = 0; i < 150; i++) {
    pathX3 = pathX2 + pathL3;
    if (pathClears(pathX2, pathX3, ROBOT_RADIUS_MM + CLEARANCE_BACK_MM)) break;
    pathX2 += 10.0f;
  }
  pathX3 = pathX2 + pathL3;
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

  // Encoder heading is now kept ALWAYS, as the fusion's slow reference.
  encoderHeadingGlobalDeg += encoderDeltaDeg;

  // ---- complementary filter ----
  // Advance by the gyro's own integrated change since the last step (it is
  // integrated in loop() far faster than this), then pull gently towards
  // the encoder heading. Without a gyro, the encoders alone.
  float fastDelta = encoderDeltaDeg;
  if (gyroOk) {
    fastDelta = gyroHeadingGlobalDeg - prevGyroForFusionDeg;
    prevGyroForFusionDeg = gyroHeadingGlobalDeg;
  }
  fusedHeadingGlobalDeg += fastDelta;

  // Calibration cross-check: total turning seen by each sensor during a
  // bypass. They should agree; reported when the bypass completes.
  if (robotState == ST_AVOID) {
    bypassTurnGyro += fabs(fastDelta);
    bypassTurnEnc  += fabs(encoderDeltaDeg);
  }

  if (gyroOk && HEADING_FUSION_TC_S > 0.0f) {
    const float a = dt / (HEADING_FUSION_TC_S + dt);
    fusedHeadingGlobalDeg +=
      a * (encoderHeadingGlobalDeg - fusedHeadingGlobalDeg);
  }

  float headingNow = globalJourneyHeadingDeg();

  float midHeadingRad =
    (
      0.5f *
      (previousJourneyHeadingDeg + headingNow)
    ) / DEG_PER_RAD;

  journeyDistanceMm +=
    centreDistance * cos(midHeadingRad);

  journeyLateralMm +=
    centreDistance * sin(midHeadingRad);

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

  // Limit how fast the target may FALL, so slowing for the obstacle (250 ->
  // 130 in a single step before) eases down at BRAKE_DECEL_MMPS2 like a stop.
  static float lastCmd = 0.0f;
  if (speed < lastCmd - BRAKE_DECEL_MMPS2 * dt) speed = lastCmd - BRAKE_DECEL_MMPS2 * dt;
  lastCmd = speed;

  // Pull-away limit - see PULLAWAY_LEAD_MMPS. While it is limiting, the
  // integrals are held still: otherwise they wind up during the climb and
  // spill over as an overshoot at the top.
  const float vNow = 0.5f * (velocityL + velocityR);
  const bool pullingAway = speed > max(0.0f, vNow) + PULLAWAY_LEAD_MMPS;
  if (pullingAway) speed = max(0.0f, vNow) + PULLAWAY_LEAD_MMPS;
  const float heldIL = integralL, heldIR = integralR;

  // LINE HOLD: a small speed DIFFERENCE between the wheels that steers the
  // robot back onto the original route line. Same structure as the bypass
  // tracker, much gentler. Zero when LINE_HOLD is false.
  float dv = 0.0f;

  if (LINE_HOLD && speed > 1.0f) {

    const float y   = journeyLateralMm;            // + = left of the line
    const float psi = globalJourneyHeadingDeg();

    const float psiRef = constrain(
      -atan(HOLD_K_CROSSTRACK * y / (speed + 20.0f)) * DEG_PER_RAD,
      -HOLD_MAX_LEAN_DEG, HOLD_MAX_LEAN_DEG);

    const float wDes  = HOLD_K_HEADING * (psiRef - psi) / DEG_PER_RAD;
    const float wMeas = gyroOk
      ? gyroRateDps / DEG_PER_RAD
      : (velocityR - velocityL) / TRACK_WIDTH_MM;

    dv = wDes * TRACK_WIDTH_MM +
         K_YAW_RATE * (wDes - wMeas) * TRACK_WIDTH_MM;
    dv = constrain(dv, -HOLD_MAX_DV, HOLD_MAX_DV);
  }

  pwmL = calculatePIff(
    speed - 0.5f * dv,
    velocityL,
    integralL,
    dt,
    learnedOffsetL
  );

  pwmR = calculatePIff(
    speed + 0.5f * dv,
    velocityR,
    integralR,
    dt,
    learnedOffsetR
  );

  if (pullingAway) { integralL = heldIL; integralR = heldIR; }

  // Learn each motor's offset - only while that wheel is steadily on target,
  // never during acceleration, when the PWM says nothing about the motor.
  const float tgtL = speed - 0.5f * dv, tgtR = speed + 0.5f * dv;
  if (velocityL > 40.0f && fabs(velocityL - tgtL) < 8.0f) {
    learnedOffsetL += 0.05f *
      ((pwmL - (FF_OFFSET + FF_SLOPE * velocityL)) - learnedOffsetL);
  }
  if (velocityR > 40.0f && fabs(velocityR - tgtR) < 8.0f) {
    learnedOffsetR += 0.05f *
      ((pwmR - (FF_OFFSET + FF_SLOPE * velocityR)) - learnedOffsetR);
  }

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
// 27. PATH TRACKING DRIVE
// ============================================================

// One control step of path tracking.
void trackPath(float speed, float dt) {

  const float x   = journeyDistanceMm - bypassStartX;
  const float y   = journeyLateralMm - bypassStartY;
  const float psi = globalJourneyHeadingDeg();

  // Where the path is, and which way it points, here.
  const float yRef    = pathY(x);
  const float psiPath = atan(pathSlope(x)) * DEG_PER_RAD;

  // 2. cross-track error -> heading target (Stanley)
  const float crossTrack = (y - yRef) * cos(psiPath / DEG_PER_RAD);
  const float psiRef = psiPath -
    atan(K_CROSSTRACK * crossTrack / (speed + CROSSTRACK_SOFT)) * DEG_PER_RAD;

  // 1. curvature feedforward, previewed slightly to cover wheel lag
  //    3. heading error -> turn rate        (both in rad/s)
  const float kappa = pathCurvature(x + speed * CURVATURE_PREVIEW_S);
  const float wDes  = kappa * speed +
                      K_HEADING * (psiRef - psi) / DEG_PER_RAD;

  // 4. turn rate -> wheel speed difference, closed on the measured rate.
  //    Gyro if present, otherwise the wheels' own speed difference.
  const float wMeas = gyroOk
    ? gyroRateDps / DEG_PER_RAD
    : (velocityR - velocityL) / TRACK_WIDTH_MM;

  float dv = wDes * TRACK_WIDTH_MM +
             K_YAW_RATE * (wDes - wMeas) * TRACK_WIDTH_MM;

  const float dvMax = 2.0f * speed * (1.0f - INNER_WHEEL_MIN_FRAC);
  dv = constrain(dv, -dvMax, dvMax);

  // Positive dv = right wheel faster = turn LEFT.
  targetL = speed - 0.5f * dv;
  targetR = speed + 0.5f * dv;
  lastDv = dv;
  lastPathY = yRef;

  pwmL = calculatePIff(targetL, velocityL, integralL, dt, learnedOffsetL);
  pwmR = calculatePIff(targetR, velocityR, integralR, dt, learnedOffsetR);

  driveMotor(PIN_PWM_L, PIN_DIR_L, LEFT_MOTOR_INVERTED,  pwmL);
  driveMotor(PIN_PWM_R, PIN_DIR_R, RIGHT_MOTOR_INVERTED, pwmR);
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

  // THE BYPASS FRAME
  //   origin:   where the robot's axle is right now
  //   x-axis:   the ORIGINAL route direction (journey heading 0)
  //   return:   to the line through this point, parallel to the route
  //
  // Why not the original line itself (journey y = 0)? Because the only thing
  // the sensor knows is that the obstacle is ahead of the robot HERE. If the
  // robot had drifted, steering back to the start line during the bypass
  // would mean planning around an obstacle in the wrong place. What IS
  // restored is the HEADING: the robot leaves the bypass pointing along the
  // original route, so it stops drifting.
  bypassStartX = journeyDistanceMm;
  bypassStartY = journeyLateralMm;
  bypassStartHeading = globalJourneyHeadingDeg();
  pathY0 = 0.0f;
  bypassTurnGyro = 0.0f;
  bypassTurnEnc  = 0.0f;

  const float measuredCm = distanceCm;
  planBypass(measuredCm);

  // HANDOVER: nothing to do. The robot does not stop, and the straight drive
  // and the bypass now use the SAME PI with the SAME motor model (including
  // the learnt per-motor offsets), so the integrals carry straight across.

  leg = LEG_CURVE_OUT;

  Serial.println();
  Serial.println(F("# ===== BYPASS START ====="));

  Serial.print(F("# obstacle at "));
  Serial.print(measuredCm, 1);
  Serial.print(F(" cm, heading from "));
  Serial.println(gyroOk ? F("GYRO + ENCODERS") : F("ENCODERS only"));

  Serial.print(F("# start: lateral "));
  Serial.print(bypassStartY, 0);
  Serial.print(F(" mm, heading "));
  Serial.print(globalJourneyHeadingDeg(), 1);
  Serial.println(F(" deg"));

  Serial.print(F("# plan: pass at lateral "));
  Serial.print(pathYPass, 0);
  Serial.print(F(" | out-curve "));
  Serial.print(pathL1, 0);
  Serial.print(pathSqueezed ? F(" mm (SQUEEZED - detected late)") : F(" mm"));
  Serial.print(F(" | straight to "));
  Serial.print(pathX2, 0);
  Serial.print(F(" | back on line at "));
  Serial.print(pathX3, 0);
  Serial.println(F(" mm"));

  Serial.print(F("# obstacle assumed "));
  Serial.print(-obsCentreY, 0);
  Serial.print(F(" mm right of the robot | rejoin "));
  Serial.print(pathYReturn == 0.0f ? F("own line") : F("ROUTE line"));
  Serial.println();
  Serial.print(F("# will rejoin "));
  Serial.print(pathX3 - obsFar, 0);
  Serial.println(F(" mm past the obstacle's far face (plan)"));
  Serial.print(F("# planned gap to obstacle: "));
  Serial.print(-(pathYPass - obsEdge) - ROBOT_RADIUS_MM, 0);
  Serial.println(F(" mm"));
}

// ============================================================
// 33. FINISH AVOIDANCE
// ============================================================

void finishAvoidance(bool converged) {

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

  // HANDOVER back to straight driving: same PI, same model - the integrals
  // simply carry on.

  leg = LEG_DONE;

  lastControlMs = now;

  Serial.println(F("# ===== BYPASS COMPLETE ====="));

  Serial.print(converged ? F("# back on line: lateral error ")
                         : F("# !! did not fully converge: lateral error "));
  Serial.print(journeyLateralMm - bypassStartY - pathYReturn, 1);
  Serial.print(F(" mm, now "));
  Serial.print(journeyLateralMm, 0);
  Serial.print(F(" mm from the route line, heading "));
  Serial.print(globalJourneyHeadingDeg(), 2);
  Serial.println(F(" deg"));

  // Where the distance went - the two numbers to compare when tuning.
  //   rejoin point late?          -> shorter return arc (j) or corner gap (n)
  //   long straightening tail?    -> the robot reached the line still angled
  const float used = journeyDistanceMm - bypassStartX;
  Serial.print(F("# planned rejoin "));
  Serial.print(pathX3 - obsFar, 0);
  Serial.print(F(" mm past the obstacle | finished "));
  Serial.print(used - obsFar, 0);
  Serial.print(F(" mm past it ("));
  Serial.print(used - pathX3, 0);
  Serial.println(F(" mm spent straightening up)"));

  // Do the gyro and the wheels agree on how much the robot turned? If not,
  // TRACK_WIDTH_MM (or COUNTS_PER_REV) is off, and the line-hold after the
  // bypass will drift, because it steers on a blend of the two.
  if (gyroOk && bypassTurnGyro > 20.0f) {
    const float ratio = bypassTurnEnc / bypassTurnGyro;
    Serial.print(F("# turning: gyro "));
    Serial.print(bypassTurnGyro, 0);
    Serial.print(F(" deg, wheels "));
    Serial.print(bypassTurnEnc, 0);
    Serial.print(F(" deg, ratio "));
    Serial.print(ratio, 3);
    if (fabs(ratio - 1.0f) > 0.05f) {
      Serial.print(F("  <- more than 5% apart: try TRACK_WIDTH_MM = "));
      Serial.print(TRACK_WIDTH_MM * ratio, 0);
    }
    Serial.println();
  }

  Serial.print(F("# forward distance used: "));
  Serial.print(used, 0);
  Serial.println(F(" mm - returning to normal straight PI drive"));
}

// ============================================================
// 34. BYPASS CONTROLLER
// ============================================================

void updateAvoidance(
  uint32_t now,
  float dt
) {

  if (safetyStopActive) {

    stopMotors();

    return;
  }

  const float x = journeyDistanceMm - bypassStartX;

  // Label only - for the LEDs, telemetry and the safety logic.
  uint8_t here =
    (x < pathX1) ? LEG_CURVE_OUT :
    (x < pathX2) ? LEG_PASS :
    (x < pathX3) ? LEG_CURVE_BACK :
                   LEG_REALIGN;

  if (here != leg) {
    leg = here;
    Serial.print(F("# bypass: "));
    Serial.println(LEG_NAMES[leg]);
  }

  // Finished once past the end of the path AND settled on the line.
  if (x >= pathX3) {

    const bool onLine =
      fabs(journeyLateralMm - bypassStartY - pathYReturn) <= FINISH_LATERAL_MM &&
      fabs(globalJourneyHeadingDeg()) <= FINISH_HEADING_DEG;

    if (onLine || x >= pathX3 + FINISH_EXTRA_MM) {
      finishAvoidance(onLine);
      return;
    }
  }

  trackPath(AVOIDANCE_SPEED, dt);
}

// ============================================================
// 35. ACTIVE SPEED
// ============================================================

// Finish approach - see getActiveTargetSpeed().
const float FINISH_CREEP_SPEED = 50.0f;   // mm/s arriving at the line
const float FINISH_EARLY_MM    = 10.0f;   // cut the motors this far before it


float getActiveTargetSpeed() {

  float speed = targetSpeed;

  if (obstacleDetected) {
    speed = min(speed, OBSTACLE_SPEED);
  }

  // SCHEDULED STOPS: brake INTO each one, timed so the robot reaches the
  // 3-second mark already almost stopped.  v <= decel x (time left - lead)
  if (robotState == ST_DRIVING && completedStops < TOTAL_STOPS) {
    const float tLeft =
      ((float)DRIVE_DURATION_MS - (float)activeDriveElapsedMs(millis())) / 1000.0f;
    speed = min(speed, max(0.0f, BRAKE_DECEL_MMPS2 * (tLeft - BRAKE_LEAD_S)));
  }

  // FINISH: the same deceleration, by distance, so the robot arrives at the
  // line at a crawl instead of coasting past the route length. Full speed is held
  // until ~5 cm from the end, so this costs almost no time.
  //   v <= sqrt(creep^2 + 2 x decel x distance left)
  const float remaining = JOURNEY_LIMIT_MM - journeyDistanceMm -
                          BRAKE_LEAD_S * 0.5f * (velocityL + velocityR);
  speed = min(speed, sqrt(FINISH_CREEP_SPEED * FINISH_CREEP_SPEED +
                          2.0f * BRAKE_DECEL_MMPS2 * max(0.0f, remaining)));

  return speed;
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
  journeyLateralMm = 0.0f;

  // The direction the robot faces now IS the original route direction.
  journeyHeadingZeroDeg = fusedHeadingGlobalDeg;

  previousJourneyHeadingDeg = 0.0f;

  robotState = ST_DRIVING;

  stateStartMs = millis();

  activeDriveAccumulatedMs = 0;

  activeDriveStartedMs = stateStartMs;

  activeDriveTimerRunning = true;

  lastControlMs = stateStartMs;

  Serial.println(F("# STAGE 7 STARTED"));

  Serial.print(F("# Route length: "));
  Serial.print(ROUTE_LENGTH_MM);
  Serial.print(F(" mm   cruise speed: "));
  Serial.print(targetSpeed, 0);
  Serial.println(F(" mm/s"));

  Serial.println(
    F("# Three 3-second drive / 1-second stop cycles")
  );

  Serial.println(
    F("# Planned-path bypass: out, pass, back to the original line")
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
    activeDriveElapsedMs(now) >= DRIVE_DURATION_MS &&
    // If the bypass handed back with too little time to brake, let the
    // brake ramp finish first (at most 0.4 s late) rather than slam to 0.
    (0.5f * (velocityL + velocityR) <= 70.0f ||
     activeDriveElapsedMs(now) >= DRIVE_DURATION_MS + 400UL)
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

  // The zero taken at power-up is not trusted: the reset button is pressed
  // with a hand on the robot. Re-take it 1.5 s before the start, when the
  // robot is sitting on the floor, and only start once it was truly still.
  static uint32_t zeroedForArm = 0xFFFFFFFFUL;
  if (gyroOk && zeroedForArm != armedAtMs &&
      now - armedAtMs >= AUTOSTART_MS - GYRO_ZERO_BEFORE_START_MS) {

    float bias = measureGyroBias(GYRO_CAL_SAMPLES);   // ~1 s

    static uint8_t zeroTries = 0;
    if (gyroCalSpread > GYRO_STILL_SPREAD && ++zeroTries < 3) {
      Serial.print(F("# ROBOT MOVED DURING GYRO ZERO (spread "));
      Serial.print(gyroCalSpread);
      Serial.println(F(") - HANDS OFF, TRYING AGAIN IN 3 s"));
      armedAtMs = millis() - (AUTOSTART_MS - GYRO_ZERO_BEFORE_START_MS) + 3000UL;
      return;
    }

    if (gyroCalSpread > GYRO_STILL_SPREAD) {
      Serial.println(F("# STILL NOT STEADY AFTER 3 TRIES - STARTING ANYWAY (zero relearnt at stop 1)"));
    }
    zeroTries = 0;
    gyroZOffset = bias;
    prevGyroForFusionDeg = gyroHeadingGlobalDeg;
    lastGyroUs = micros();
    zeroedForArm = armedAtMs;
    Serial.print(F("# GYRO ZEROED ON THE FLOOR: "));
    Serial.print(gyroZOffset, 1);
    Serial.print(F("  spread "));
    Serial.print(gyroCalSpread);
    Serial.print(F("  I2C failures so far "));
    Serial.println(gyroReadFailures);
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

// ------------------------------------------------------------
// TRIAL-AND-ERROR TUNING OVER SERIAL - no re-uploading between trials.
//
//   j / k   return arc       20 mm shorter / longer   (BACK_CURVE_MM)
//   n / m   corner gap        5 mm smaller / larger   (CLEARANCE_BACK_MM)
//   u / i   side gap          5 mm smaller / larger   (CLEARANCE_MM)
//   v       show the current values and what they will do
//
// Changes apply from the NEXT obstacle. They last until the Arduino resets
// (unplugging, the reset button, or re-opening the Serial Monitor), so once
// you are happy, press v and copy the three printed lines into the code.
// ------------------------------------------------------------

void printTuning() {

  Serial.println(F("# ---- bypass tuning - copy these into the code to keep ----"));
  Serial.print(F("# float CLEARANCE_MM = "));      Serial.print(CLEARANCE_MM, 0);      Serial.println(F(".0f;"));
  Serial.print(F("# float CLEARANCE_BACK_MM = ")); Serial.print(CLEARANCE_BACK_MM, 0); Serial.println(F(".0f;"));
  Serial.print(F("# float BACK_CURVE_MM = "));     Serial.print(BACK_CURVE_MM, 0);     Serial.println(F(".0f;"));

  // Plan a bypass for a typical detection, straight on the line, and say
  // what it would do. Only when not avoiding - a live plan is never touched.
  if (robotState == ST_AVOID) return;

  bypassStartHeading = 0.0f;
  bypassStartY = 0.0f;
  planBypass(AVOIDANCE_TRIGGER_CM);

  Serial.print(F("# preview, obstacle seen at "));
  Serial.print(AVOIDANCE_TRIGGER_CM, 0);
  Serial.print(F(" cm: passes "));
  Serial.print(-(pathYPass - obsEdge) - ROBOT_RADIUS_MM, 0);
  Serial.print(F(" mm from it, rejoins the line "));
  Serial.print(pathX3 - obsFar, 0);
  Serial.println(F(" mm past its far face"));
}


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
          280.0f,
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

        // Zero the journey too, so 'r' sets up the 1 m PUSH TEST:
        // press r, push the robot exactly 1 m along a tape, read JOURNEY_MM.
        if (robotState == ST_IDLE || robotState == ST_COMPLETE) {
          journeyDistanceMm = 0.0f;
          journeyLateralMm = 0.0f;
          journeyHeadingZeroDeg = fusedHeadingGlobalDeg;
          previousJourneyHeadingDeg = 0.0f;
        }

        Serial.println(F("# ENCODERS + JOURNEY RESET - push 1 m, JOURNEY_MM should read 1000"));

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

          prevGyroForFusionDeg = 0.0f;

          lastGyroUs = micros();

          Serial.print(F("# GYRO BIAS: "));
          Serial.println(gyroZOffset, 1);

        } else {

          Serial.println(
            F("# GYRO RECALIBRATION ONLY WHEN IDLE")
          );
        }

        break;


      // ---- live bypass tuning ----
      case 'j': case 'J':
        BACK_CURVE_MM = max(240.0f, BACK_CURVE_MM - 20.0f);
        printTuning();
        break;

      case 'k': case 'K':
        BACK_CURVE_MM = min(500.0f, BACK_CURVE_MM + 20.0f);
        printTuning();
        break;

      case 'n': case 'N':
        CLEARANCE_BACK_MM = max(20.0f, CLEARANCE_BACK_MM - 5.0f);
        printTuning();
        break;

      case 'm': case 'M':
        CLEARANCE_BACK_MM = min(100.0f, CLEARANCE_BACK_MM + 5.0f);
        printTuning();
        break;

      case 'u': case 'U':
        CLEARANCE_MM = max(30.0f, CLEARANCE_MM - 5.0f);
        printTuning();
        break;

      case 'i': case 'I':
        CLEARANCE_MM = min(120.0f, CLEARANCE_MM + 5.0f);
        printTuning();
        break;

      case 'v': case 'V':
        printTuning();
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
    F("# WHEEL PI: KP=0.20 KI=0.50, speed-scaled feedforward + learnt motor offsets")
  );

  Serial.print(F("# COUNTS PER REV: "));
  Serial.println(COUNTS_PER_REV, 1);

  Serial.print(F("# JOURNEY LIMIT: "));
  Serial.println(JOURNEY_LIMIT_MM, 0);

  Serial.println(F("# PLANNED-PATH BYPASS"));

  Serial.print(F("# OBSTACLE: "));
  Serial.print(OBSTACLE_WIDTH_MM, 0);
  Serial.print(F(" x "));
  Serial.print(OBSTACLE_DEPTH_MM, 0);
  Serial.print(F(" mm | CLEARANCE: "));
  Serial.print(CLEARANCE_MM, 0);
  Serial.println(F(" mm"));

  Serial.print(F("# ROBOT RADIUS: "));
  Serial.print(ROBOT_RADIUS_MM, 0);
  Serial.print(F(" mm | SENSOR AHEAD OF AXLE: "));
  Serial.print(SENSOR_AHEAD_MM, 0);
  Serial.println(F(" mm"));

  Serial.print(F("# HEADING: "));
  Serial.println(gyroOk ? F("GYRO (re-zeroed on the floor before start and at every stop)") : F("ENCODERS ONLY - GYRO NOT FOUND"));

  Serial.println(
    F("# COMMANDS: w=start x=stop +/-=speed r=reset g=gyro p=telemetry")
  );

  Serial.println(
    F("# BYPASS TUNING: j/k return arc  n/m corner gap  u/i side gap  v=show")
  );

  printTuning();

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
      journeyDistanceMm >= JOURNEY_LIMIT_MM - FINISH_EARLY_MM
    ) {

      stopMotors();

      robotState = ST_COMPLETE;

      activeDriveTimerRunning = false;

      autoStartArmed = false;

      Serial.print(F("# FINISH: "));
      Serial.print(ROUTE_LENGTH_MM);
      Serial.println(F(" MM ROUTE LENGTH REACHED"));

      // DISTANCE CHECK - the robot stops when it BELIEVES it has gone ROUTE_LENGTH_MM.
      // Measure how far it really went, from the start mark, with a tape:
      //   about 3.62 m  -> COUNTS_PER_REV is right
      //   anything else -> COUNTS_PER_REV = 720 x (ROUTE_LENGTH_MM / real mm)
      // An over-reading odometer makes the bypass pass closer and turn back
      // earlier than planned - which is what the test video looked like.
      Serial.print(F("# CHECK: tape-measure from the start mark. Should be "));
      Serial.print(ROUTE_LENGTH_MM);
      Serial.println(F(" mm."));
      Serial.print(F("#        If not: COUNTS_PER_REV = 720 x "));
      Serial.print(ROUTE_LENGTH_MM);
      Serial.println(F(" / (real distance in mm)"));
      Serial.print(F("# sideways from the start line: "));
      Serial.print(journeyLateralMm, 0);
      Serial.println(F(" mm"));
    }


    // --------------------------------------------------------
    // AVOIDANCE CONTROL
    // --------------------------------------------------------

    if (robotState == ST_AVOID) {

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
    Serial.print(globalJourneyHeadingDeg(), 1);


    Serial.print(F(",JOURNEY_MM,"));
    Serial.print(journeyDistanceMm, 0);


    // Sideways from the ORIGINAL line, whole run. Positive = left.
    Serial.print(F(",LAT,"));
    Serial.print(journeyLateralMm, 0);


    // During a bypass: distance into it, and where the path wants you.
    Serial.print(F(",BX,"));
    if (robotState == ST_AVOID) Serial.print(journeyDistanceMm - bypassStartX, 0);
    else Serial.print(F("-"));

    Serial.print(F(",YREF,"));
    if (robotState == ST_AVOID) Serial.print(bypassStartY + lastPathY, 0);
    else Serial.print(F("-"));


    Serial.print(F(",VL,"));
    Serial.print(velocityL, 1);


    Serial.print(F(",VR,"));
    Serial.print(velocityR, 1);


    Serial.print(F(",PWM_L,"));
    Serial.print(pwmL);


    Serial.print(F(",PWM_R,"));
    Serial.print(pwmR);


    Serial.print(F(",DV,"));
    Serial.print(robotState == ST_AVOID ? lastDv : 0.0f, 0);


    Serial.print(F(",STOPS,"));
    Serial.print(completedStops);


    Serial.print(F(",GYRO,"));
    Serial.println(gyroOk ? 1 : 0);
  }
}
