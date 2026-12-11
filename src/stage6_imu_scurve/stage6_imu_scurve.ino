#include <Arduino.h>
#include <Wire.h>

// ============================================================
// TI-RSLK MAX - STAGE 6: GYRO-ASSISTED ODOMETRY + S-CURVE BYPASS
// Arduino Uno + MPU-6050
//
// The best of both approaches, on this robot's existing wiring.
//
// FROM THE REFERENCE CODE (the better high-level logic):
//   - 2D odometry: distance travelled is split into progress ALONG the
//     original line (routeMm) and drift SIDEWAYS from it (lateralMm).
//   - PD heading controller, so the robot holds a DIRECTION rather than just
//     matching two wheel speeds.
//   - Line holding: a sideways offset is turned into a small heading target,
//     so drift is steered out continuously instead of accumulating.
//   - Bypass as one smooth S-curve whose legs end on MEASURED POSITION, never
//     on a counted turn. No pivots, no stopping.
//   - Speed reduced in proportion to obstacle distance.
//   - Median-of-3 ultrasonic.
//
// KEPT FROM THIS ROBOT'S OWN CODE (the better low-level control):
//   - Quadrature encoders read on both channels: twice the resolution of the
//     reference code, and direction is measured rather than assumed.
//   - Per-wheel PI speed control, so a weaker motor is corrected instead of
//     silently running slow and leaving the heading loop to fight it.
//   - Close-range safety stop (the reference code has none).
//   - Non-blocking main loop: 'x' always works, even mid-manoeuvre.
//   - Mode LEDs and the 7 second auto-start.
//
// ADDED HERE, in neither original:
//   1. GYRO BIAS RE-ZEROED AT EVERY SCHEDULED STOP. Gyro bias drifts as the
//      chip warms up, and a drifting bias integrates straight into heading
//      error. The robot is already standing still for 1 s three times, which
//      is a free opportunity to re-measure it.
//   2. BOTH HEADINGS REPORTED. Heading is computed from the gyro AND,
//      independently, from the difference between the two wheels. The
//      telemetry shows both. If they diverge, TRACK_WIDTH_MM is wrong - a
//      calibration check the robot performs on itself.
//   3. GRACEFUL FALLBACK. If the MPU-6050 does not answer at boot, the robot
//      uses encoder-derived heading and says so, rather than failing.
//   4. RUNAWAY GUARDS. In normal driving, a heading more than 45 degrees off
//      the route, or more than 600 mm of sideways error, stops the robot and
//      prints a diagnosis instead of letting it drive on across the room.
//
// CONVENTIONS
//   heading: degrees, 0 = route direction at the start of the run,
//            POSITIVE = left (counter-clockwise from above).
//   lateral: mm, POSITIVE = left of the original line.
//   The bypass goes RIGHT, so it uses negative headings and lateral values.
//
// MPU-6050 WIRING (GY-521 breakout)
//   VCC -> Arduino 5V      (the breakout has its own 3.3 V regulator)
//   GND -> common ground
//   SDA -> A4
//   SCL -> A5
//   AD0 -> GND  or left unconnected  (address 0x68)
//   Mount it FLAT, Z axis vertical, screwed down firmly, away from the motors.
//   A0-A2 are the LEDs, so A4/A5 are the only I2C pins free - this is why the
//   LEDs sit where they do.
//
// FIRST THING TO CHECK: turn the robot LEFT by hand and watch HEAD_G in the
// telemetry. It must INCREASE. If it decreases, set GYRO_Z_INVERTED = true.
//
// Serial: w start now | x stop | +/- speed | r reset | g re-zero gyro | p telemetry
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
const uint32_t ECHO_TIMEOUT_US = 12000;   // ~2 m, and caps how long pulseIn blocks

// -------------------- MODE LEDS -----------------------------
const uint8_t PIN_LED_DRIVE = A0;   // green
const uint8_t PIN_LED_STOP  = A1;   // red
const uint8_t PIN_LED_AVOID = A2;   // yellow

const uint32_t IDLE_BLINK_MS      = 500;
const uint32_t IDLE_BLINK_FAST_MS = 125;


// ############################################################
// ##                                                        ##
// ##          T U N I N G   B L O C K   -   EDIT HERE       ##
// ##                                                        ##
// ##  Everything you are likely to want to change is in     ##
// ##  this one block. Nothing below "END OF TUNING BLOCK"   ##
// ##  normally needs touching.                              ##
// ##                                                        ##
// ##  Every line gives its UNIT and what it AFFECTS.        ##
// ##  Where changing one value forces another, it says so.  ##
// ##                                                        ##
// ############################################################

// == 1. SPEED ================================================
// CRUISE_SPEED is the normal travelling speed on the straight.
// It is not const: '+' and '-' on the serial monitor change it live, so you
// can find a good value without re-uploading, then write it in here.
// BACK TO 120 - the speed that demonstrably ran well. Raise it with '+' in
// 10 mm/s steps once the straight line is solid again, and only after 'm'.
float       CRUISE_SPEED    = 120.0f;   // mm/s  normal driving
const float AVOID_SPEED     = 100.0f;   // mm/s  held through the whole bypass
const float SLOWEST_SPEED   =  80.0f;   // mm/s  at the bypass trigger distance

// The PWM ceiling. The motors are 4.5 V rated and the pack delivers about
// 8.4 V, so 150/255 is already roughly 4.9 V average - at the rating.
// Raising this to 165 gives about 5.4 V and buys perhaps 50 mm/s more top
// speed, at the cost of motor life. 150 is the safe value; do not exceed 170.
const int   PWM_MAX = 150;
const int   PWM_MIN = 0;

// PWM held back from the forward speed so the steering always has authority.
// This is what stops the robot losing the ability to correct when the weaker
// motor hits PWM_MAX. See the boot-time headroom check in setup().
const float STEER_RESERVE_PWM = 25.0f;

// How fast the commanded speed is allowed to change, mm/s per second.
// This is the SOFT START. Asking for full speed instantly makes both PI loops
// wind up and slam into PWM_MAX, and while both wheels are clipped the heading
// controller cannot steer at all - the robot leaves the line before it has any
// control. Ramping removes that window. 600 reaches 250 mm/s in 0.42 s.
// Lower = gentler and straighter off the mark; higher = snappier.
const float SPEED_SLEW_MMPS2 = 600.0f;

// == 2. OBSTACLE DISTANCES ===================================
// All measured from the FACE OF THE SENSOR, in cm.
// RAISING AVOID_DIST_CM LENGTHENS THE BYPASS. PASS_MM is derived from it
// automatically (see section 4), so the manoeuvre stays safe, but the robot
// travels further. Roughly 10 mm of extra forward travel per 10 mm of trigger.
// REVERTED to the values that worked. 45 cm was too far out: a low-mounted
// HC-SR04 angled even slightly downwards reads the FLOOR at roughly 40-70 cm,
// and a single such reading used to launch the whole bypass instantly. That is
// what "swerving before it detects anything" was - it WAS detecting, falsely.
const float SLOW_DIST_CM     = 70.0f;   // start slowing down here
const float AVOID_DIST_CM    = 30.0f;   // begin the bypass here
const float CLEAR_DIST_CM    = 80.0f;   // consider the way clear again
const float SAFETY_STOP_CM   = 15.0f;   // emergency stop, something too close
const float SAFETY_RESUME_CM = 20.0f;   // and resume once it is this far
const uint32_t SENSOR_INTERVAL_MS = 60; // ping period, ms

// How many CONSECUTIVE pings must agree before the bypass is committed to.
// Previously one single reading below AVOID_DIST_CM launched the manoeuvre, so
// one bad echo - a floor bounce, a passing foot, a corner - sent the robot off
// the line and there was no way back. 3 pings is about 180 ms, during which the
// robot is already slowing down because of SLOW_DIST_CM, so nothing is lost.
const uint8_t OBSTACLE_CONFIRM_PINGS = 3;

// The bypass cannot be triggered in the first part of the route. At the moment
// the robot starts, the sensor has not settled and anything in front of the
// start line would fire it immediately. Set to 0 to disable.
const float BYPASS_ARM_MM = 250.0f;

// == 3. OBSTACLE AND ROBOT SIZE ==============================
// Measure these with a ruler. They size the bypass.
const float OBSTACLE_WIDTH_MM   = 100.0f;  // across the robot's path
const float OBSTACLE_DEPTH_MM   = 100.0f;  // along the robot's path
const float ROBOT_HALF_WIDTH_MM =  75.0f;  // centre line to outer wheel edge
const float SENSOR_TO_REAR_MM   = 160.0f;  // sensor face to the robot's back
const float PASS_CLEARANCE_MM   =  60.0f;  // air you want between them

// == 4. BYPASS SHAPE =========================================
// The bypass is one S-curve: curve out, run alongside, curve back, realign.
// Each leg ends on MEASURED POSITION, never on a timer or a counted turn.
const float CURVE_ANGLE_DEG = 55.0f;   // how hard it leans while moving across
                                       // bigger = gets across sooner but needs
                                       // more room to straighten up again
const float RAMP_MM         = 120.0f;  // travel over which the lean blends in

// How far right of the line to pass. Recommended minimum:
//   ROBOT_HALF_WIDTH + OBSTACLE_WIDTH/2 + PASS_CLEARANCE + 35 mm body sweep
//   = 75 + 50 + 60 + 35 = 220 mm
const float SIDE_OFFSET_MM  = 220.0f;

// Forward travel alongside the obstacle. LEAVE THIS AT 0 for automatic.
// Automatic guarantees the robot's REAR has cleared the obstacle's rear before
// it starts curving back in - the thing that, if you get it wrong, makes the
// robot clip the obstacle with its back half. setup() prints what it chose.
// Set a number here only to override it deliberately.
const float PASS_MM_MANUAL  = 0.0f;

const float NEAR_LINE_MM    = 50.0f;   // "back on the line" tolerance
const float LEG_MAX_MM      = 900.0f;  // per-leg distance cap, safety net
const uint32_t LEG_TIMEOUT_MS = 9000;  // per-leg time cap, safety net

// == 5. STRAIGHT-LINE TRIM ===================================
// The single knob for "it still pulls to one side".
// Use it only AFTER checking the telemetry (see the notes at the end of this
// file), because it hides a cause rather than fixing one.
//   robot drifts RIGHT  ->  make this MORE POSITIVE  (+0.5 at a time)
//   robot drifts LEFT   ->  make this MORE NEGATIVE
// Degrees. Anything over about 3 means something else is wrong.
const float STEER_TRIM_DEG = 0.0f;

// == 6. CALIBRATION ==========================================
// COUNTS_PER_REV sets the DISTANCE SCALE. Everything else - route length,
// bypass geometry, lateral error - is measured in units it defines, so this
// is the most important number in the file.
// Verified by pushing the robot 1.000 m and reading ROUTE: got 1008 mm.
// If a 1 m test now reads about 1180, the old 720 was right after all and the
// low readings were the Arduino browning out and dropping encoder interrupts.
const float WHEEL_DIAMETER_MM = 70.0f;
const float COUNTS_PER_REV    = 607.0f;
const float TRACK_WIDTH_MM    = 148.0f;  // only feeds the HEAD_E cross-check

// == 7. MOTOR BALANCE =======================================
// Feedforward: the PWM each wheel needs BEFORE any correction.
//   pwm = FF_OFFSET + FF_SLOPE_x * target_speed
//
// SEPARATE SLOPES PER WHEEL. This is the important change. Measured on the
// floor, both wheels held 109 mm/s with PWM_L = 51 and PWM_R = 33 - the left
// motor needs 55 % more drive for the same speed. With one shared slope the
// integrator had to discover that gap every single time the robot moved off,
// which is what pushed the left wheel into PWM_MAX during the first second.
//   slope_L = (51 - 8) / 109 = 0.394
//   slope_R = (33 - 8) / 109 = 0.229
// If you re-measure, drive at a steady speed, read PWM_L/PWM_R and VL/VR from
// the telemetry, and recompute: slope = (PWM - FF_OFFSET) / speed
// A DC motor needs  pwm = (R*T_friction/k + k*omega) / V_supply, so:
//   the OFFSET term is friction  - differs between wheels (stiffer gearbox,
//                                  a wheel rubbing, tighter bearing)
//   the SLOPE  term is back-EMF  - same motor type means the SAME slope
// So two motors off one production line should share a slope and differ in
// offset. An earlier version of this file split the SLOPE instead, which fitted
// the single measured point but over-drove the left wheel by about 23 PWM at
// 250 mm/s and pushed the robot right. One data point cannot separate the two.
//
// SET BACK TO THE SHARED VALUES FROM THE WORKING VERSION. Both of the
// per-wheel fits that were tried were extrapolated from a single data point and
// both made things worse, so neither is in the loop any more. The per-wheel
// STRUCTURE is kept, with identical numbers in both, so that 'm' can fill in
// measured values later. Until then the per-wheel PI loops handle the
// asymmetry the same way they did when it was running well.
const float FF_OFFSET_L = 8.0f;
const float FF_OFFSET_R = 8.0f;
const float FF_SLOPE_L  = 0.31f;
const float FF_SLOPE_R  = 0.31f;

// == 8. ROUTE SEQUENCE =======================================
const uint32_t DRIVE_DURATION_MS = 3000;  // drive for 3 s
const uint32_t STOP_DURATION_MS  = 1000;  // wait 1 s
const uint8_t  TOTAL_STOPS       = 3;     // three times
const uint32_t AUTOSTART_MS      = 7000;  // 0 disables; 'w' then starts it
const uint32_t FINAL_WARNING_MS  = 2000;  // LED blinks fast for the last 2 s

// == 9. CONTROL GAINS ========================================
// Per-wheel speed loop. Raise KP for a stiffer response, KI to kill steady
// error faster. Too much of either makes the wheels hunt audibly.
float KP = 0.20f;
float KI = 0.50f;
const float INTEGRAL_LIMIT = 60.0f;

// Heading loop. Output is a wheel-speed DIFFERENCE in mm/s.
// The gains are a FRACTION OF THE CURRENT SPEED, not absolute, because how
// sharply the robot curves depends on the wheel difference divided by the
// forward speed. Scaling with speed keeps the shape of a correction the same
// at any speed, so CRUISE_SPEED can change without retuning these.
// These three reproduce the previously tuned 4.0 / 0.8 / 70 exactly at
// 120 mm/s.  Robot weaves = KP too high or KD too low. Robot wanders back to
// the line too slowly = KP too low.
const float KP_HEAD_FRAC  = 0.0333f;   // per degree of heading error
const float KD_HEAD_FRAC  = 0.00667f;  // per deg/s of turn rate (damping)
const float MAX_HEAD_FRAC = 0.583f;    // clamp on the difference

// Line holding: sideways offset becomes a small heading target.
const float K_LAT_DEG_PER_MM = 0.10f;  // 10 mm off line -> 1 deg of lean back
const float MAX_LAT_DEG      = 10.0f;  // never lean more than this to return

// == 10. SAFETY GUARDS =======================================
// In normal driving the commanded heading never leaves +/-MAX_LAT_DEG, so a
// heading this far off means something unexpected - a bump, a stalled wheel,
// a wheel off the ground. Applied ONLY in DRIVING and CRUISE, never during the
// bypass, whose legs deliberately reach CURVE_ANGLE_DEG.
const float MAX_HEADING_OFF_DEG = 45.0f;
const float MAX_LATERAL_OFF_MM  = 600.0f;

// ############################################################
// ##              E N D   O F   T U N I N G   B L O C K     ##
// ##     Below here is machinery. You should not need to     ##
// ##     change any of it to alter speeds or distances.      ##
// ############################################################


// -------------------- AUTOMATIC START -----------------------
// Counted from the END of setup, so the gyro calibration time is not included.
// SAFETY: the robot drives off by itself. Opening the Serial Monitor resets
// the Uno and restarts the countdown. Press 'x' to cancel.
bool     autoStartArmed = (AUTOSTART_MS > 0);
uint32_t armedAtMs = 0;

// -------------------- IMU -----------------------------------
const uint8_t  MPU_ADDR     = 0x68;
const float    GYRO_SCALE   = 65.5f;    // LSB per deg/s at +/-500 dps
const bool     GYRO_Z_INVERTED = false; // flip if HEAD_G falls when turning left
const float    GYRO_DEADBAND_DPS = 0.30f;  // ignore noise below this, or it integrates into drift
const int      GYRO_CAL_SAMPLES  = 500;    // ~1.1 s at boot, robot must be still

float    gyroZOffset = 0.0f;
bool     gyroOk = false;
uint32_t lastGyroUs = 0;

// Bias re-zero during the scheduled stops
long     biasSum = 0;
uint16_t biasCount = 0;
const uint32_t BIAS_SETTLE_MS = 300;   // let the chassis stop rocking first
const float    BIAS_BLEND     = 0.30f; // how much of a new estimate to accept
const float    BIAS_MAX_STEP  = 50.0f; // LSB; a bigger jump means it was not still

// -------------------- DERIVED -------------------------------
const float MM_PER_TICK = (PI * WHEEL_DIAMETER_MM) / COUNTS_PER_REV;
const float DEG_PER_RAD = 57.29578f;

// The fastest either wheel can be asked for while still leaving
// STEER_RESERVE_PWM of PWM for the heading controller to work with. Taken from
// whichever wheel runs out of PWM first.
// Capped at 320, because the feedforward is fitted around 109 mm/s and a
// straight-line extrapolation well beyond that is not trustworthy. Run 'm' and
// the cap can be lifted with real numbers behind it.
const float MAX_WHEEL_SPEED_L = ((float)PWM_MAX - STEER_RESERVE_PWM - FF_OFFSET_L) / FF_SLOPE_L;
const float MAX_WHEEL_SPEED_R = ((float)PWM_MAX - STEER_RESERVE_PWM - FF_OFFSET_R) / FF_SLOPE_R;
const float MAX_WHEEL_SPEED   = min(320.0f, min(MAX_WHEEL_SPEED_L, MAX_WHEEL_SPEED_R));

// Forward travel used up by one curve leg, and the straight run alongside the
// obstacle. Both are worked out in setup() and printed, so the numbers the
// robot is actually using are never a guess.
float curveFwdMm = 0.0f;
float PASS_MM    = 0.0f;

// Commanded speed after slew limiting - the soft start. Reset whenever the
// drive controller is reset, so every move-off and every resume is ramped.
float cmdSpeed = 0.0f;

// -------------------- TURN CALIBRATION TEST -----------------
// 'k' pivots the robot in place by +TURN_TEST_DEG (left), 'l' by -TURN_TEST_DEG
// (right). The GYRO decides when to stop, because it is the accurate one; the
// ENCODER heading is then read to see what it thought, and the robot works out
// the track width that would have made the two agree.
//
// WHEELS MUST BE ON THE FLOOR. The encoder heading comes from the wheels
// rolling: lifted off the ground they measure nothing, which is why a
// hand-held turn shows HEAD_E = 0.
//
// Caveat: a pivot in place scrubs the wheels sideways, which the encoders
// read as travel, so the track width this reports is slightly larger than the
// true geometric one. Treat it as useful rather than exact.
const float    TURN_TEST_DEG       = 90.0f;
const float    TURN_TEST_SPEED     = 60.0f;   // mm/s per wheel during the pivot
const float    TURN_TEST_CRAWL     = 25.0f;   // slower over the last few degrees
const float    TURN_TEST_SLOW_DEG  = 15.0f;   // where the crawl starts
const uint32_t TURN_TEST_TIMEOUT_MS = 15000;
const uint32_t TURN_TEST_SETTLE_MS  = 600;    // let it coast to a stop before reading

const uint32_t CONTROL_INTERVAL_MS   = 50;   // 20 Hz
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

int calculatePI(float target, float measured, float &integral, float dt, float ffOffset, float ffSlope) {
  if (target < 1.0f) { integral = 0.0f; return 0; }   // told to stop: stop

  const float error = target - measured;
  const float cand  = constrain(integral + KI * error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  const float ff    = ffOffset + ffSlope * target;
  const float out   = ff + KP * error + cand;
  const float lim   = constrain(out, (float)PWM_MIN, (float)PWM_MAX);

  // Anti-windup: integrate only when not saturated, or when the error would
  // bring the output back out of saturation.
  if (out == lim || (out > PWM_MAX && error < 0) || (out < PWM_MIN && error > 0)) {
    integral = cand;
  }
  return (int)lim;
}

void resetDriveController() {
  integralL = 0.0f; integralR = 0.0f;
  cmdSpeed = 0.0f;                 // every move-off is soft-started
  pwmL = 0; pwmR = 0;
  previousTicksL = readTicks(ticksL);
  previousTicksR = readTicks(ticksR);
  velocityL = 0.0f; velocityR = 0.0f;
}

// -------------------- IMU -----------------------------------
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

int16_t readGyroZRaw() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);                     // GYRO_ZOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)2, (uint8_t)true);
  if (Wire.available() < 2) return 0;
  const uint8_t hi = Wire.read();       // fixed read order
  const uint8_t lo = Wire.read();
  return (int16_t)(((uint16_t)hi << 8) | lo);
}

// Measure the resting output so it can be subtracted. The robot MUST be still.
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

  // WHO_AM_I: confirms the chip is actually there before trusting anything.
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(MPU_ADDR, (uint8_t)1, (uint8_t)true);
  if (Wire.available() < 1) return false;
  const uint8_t who = Wire.read();
  if (who != 0x68 && who != 0x70 && who != 0x72) return false;  // 6050 / 6500 / 9250

  if (!mpuWrite(0x6B, 0x00)) return false;   // wake up
  if (!mpuWrite(0x1B, 0x08)) return false;   // gyro range +/-500 dps
  if (!mpuWrite(0x1A, 0x03)) return false;   // DLPF ~44 Hz, less noise
  delay(100);

  gyroZOffset = measureGyroBias(GYRO_CAL_SAMPLES);
  lastGyroUs = micros();
  return true;
}

// -------------------- ODOMETRY ------------------------------
// Heading comes from the GYRO, which is immune to wheel-size and track-width
// error. Distance comes from the ENCODERS, which are far better at distance
// than a gyro could ever be. The two together give position.
float headingDeg   = 0.0f;   // the one the controller uses
float headingRate  = 0.0f;   // deg/s
float headingEncDeg = 0.0f;  // independent encoder-derived heading, cross-check only
float routeMm      = 0.0f;   // along the original line
float lateralMm    = 0.0f;   // sideways from it, + = left
float odometerMm   = 0.0f;   // total path length, for leg distances

long odoPrevL = 0, odoPrevR = 0;

void resetOdometry() {
  headingDeg = 0.0f; headingRate = 0.0f; headingEncDeg = 0.0f;
  routeMm = 0.0f; lateralMm = 0.0f; odometerMm = 0.0f;
  odoPrevL = readTicks(ticksL);
  odoPrevR = readTicks(ticksR);
  lastGyroUs = micros();
}

// Integrated every loop pass, on its own micros() clock, so heading stays
// accurate even though the control loop only runs at 20 Hz.
void updateGyro() {
  if (!gyroOk) return;

  const uint32_t nowUs = micros();
  float dt = (nowUs - lastGyroUs) * 1e-6f;
  lastGyroUs = nowUs;
  if (dt <= 0.0f || dt > 0.1f) dt = 0.0f;    // ignore a stalled or absurd interval

  float r = (readGyroZRaw() - gyroZOffset) / GYRO_SCALE;
  if (GYRO_Z_INVERTED) r = -r;
  if (fabs(r) < GYRO_DEADBAND_DPS) r = 0.0f; // stops noise integrating into drift

  headingRate = r;
  headingDeg += r * dt;
}

// Distance from the encoders; the encoder-only heading is kept alongside as a
// cross-check on TRACK_WIDTH_MM.
void updateOdometry() {
  const long l = readTicks(ticksL), r = readTicks(ticksR);
  const float dL = (l - odoPrevL) * MM_PER_TICK;
  const float dR = (r - odoPrevR) * MM_PER_TICK;
  odoPrevL = l; odoPrevR = r;

  const float d   = 0.5f * (dL + dR);
  const float dTh = ((dR - dL) / TRACK_WIDTH_MM) * DEG_PER_RAD;
  headingEncDeg += dTh;

  // No gyro: fall back to the encoder heading so the robot still works.
  if (!gyroOk) {
    headingDeg  = headingEncDeg;
    headingRate = dTh;        // rough, but only used for damping
  }

  // Integrate at the mid-point heading: more accurate through a curve than
  // using the heading at either end of the interval.
  const float midRad = (headingDeg - 0.5f * dTh) / DEG_PER_RAD;
  routeMm    += d * cos(midRad);
  lateralMm  += d * sin(midRad);
  odometerMm += fabs(d);
}

// -------------------- HEADING CONTROL -----------------------
// A heading error becomes a wheel-speed difference; the per-wheel PI loops
// then make that difference actually happen. Both targets stay >= 0, so the
// robot curves instead of pivoting.
void driveHeading(float speedRequest, float targetHeadingDeg, float dt) {
  // SOFT START. Asking for full speed instantly winds both PI loops up into
  // PWM_MAX, and while BOTH wheels are clipped the heading controller has no
  // authority whatsoever - which is precisely when the robot leaves the line.
  // Slew-limiting the request keeps steering available from the first instant.
  // This also smooths every resume after the three scheduled stops.
  if (SPEED_SLEW_MMPS2 <= 0.0f) {
    cmdSpeed = speedRequest;          // ramp disabled
  } else {
    const float maxStep = SPEED_SLEW_MMPS2 * dt;
    cmdSpeed += constrain(speedRequest - cmdSpeed, -maxStep, maxStep);
  }
  const float speed = cmdSpeed;

  // STEER_TRIM_DEG biases the heading target: positive leans LEFT.
  const float err = (targetHeadingDeg + STEER_TRIM_DEG) - headingDeg;
  const float sp  = max(40.0f, speed);        // floor, so control is kept at low speed
  float corr = (KP_HEAD_FRAC * sp) * err - (KD_HEAD_FRAC * sp) * headingRate;
  const float lim = MAX_HEAD_FRAC * sp;
  corr = constrain(corr, -lim, lim);

  // STEERING WINS OVER SPEED. If the faster wheel would exceed what PWM_MAX
  // can deliver, give up forward speed rather than truncate the correction.
  // Clipping one wheel only is what turns a small heading error into a curve
  // the controller cannot pull out of.
  float base = speed;
  const float peak = base + fabs(corr);
  if (peak > MAX_WHEEL_SPEED) base -= (peak - MAX_WHEEL_SPEED);
  if (base < 0.0f) base = 0.0f;

  const float tL = max(0.0f, base - corr);
  const float tR = max(0.0f, base + corr);

  pwmL = calculatePI(tL, velocityL, integralL, dt, FF_OFFSET_L, FF_SLOPE_L);
  pwmR = calculatePI(tR, velocityR, integralR, dt, FF_OFFSET_R, FF_SLOPE_R);

  driveMotor(PIN_PWM_L, PIN_DIR_L, LEFT_MOTOR_INVERTED, pwmL);
  driveMotor(PIN_PWM_R, PIN_DIR_R, RIGHT_MOTOR_INVERTED, pwmR);
}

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
  if (d <= 0.0f) d = 999.0f;
  usBuf[usIdx] = d;
  usIdx = (usIdx + 1) % 3;
  obstacleCm = median3(usBuf[0], usBuf[1], usBuf[2]);
}

// -------------------- STATES --------------------------------
// Plain constants: the Arduino IDE generates prototypes above type
// definitions, so an enum named in a signature fails to compile.
const uint8_t ST_IDLE    = 0;
const uint8_t ST_DRIVING = 1;
const uint8_t ST_STOPPED = 2;
const uint8_t ST_CRUISE  = 3;
const uint8_t ST_AVOID   = 4;
const uint8_t ST_FAULT   = 5;   // stopped because a runaway guard tripped
const uint8_t ST_TURNTEST = 6;  // powered pivot for the track-width measurement
const uint8_t ST_MOTORTEST = 7; // straight speed-hold drive to measure the motors

uint8_t robotState = ST_IDLE;
uint8_t resumeState = ST_DRIVING;
uint8_t completedStops = 0;

uint32_t stateStartMs = 0;
uint32_t lastControlMs = 0;
uint32_t lastTelemetryMs = 0;
bool telemetryOn = true;

bool safetyStopActive = false;
bool obstacleNear = false;
uint32_t safetyStopStartMs = 0;

// -------------------- BYPASS LEGS ---------------------------
const uint8_t LEG_CURVE_OUT  = 0;
const uint8_t LEG_PASS       = 1;
const uint8_t LEG_CURVE_BACK = 2;
const uint8_t LEG_REALIGN    = 3;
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
  legFromDeg = headingDeg;

  switch (l) {
    case LEG_CURVE_OUT:  legToDeg = -CURVE_ANGLE_DEG; break;
    case LEG_PASS:       legToDeg = 0.0f;             break;
    case LEG_CURVE_BACK: legToDeg = +CURVE_ANGLE_DEG; break;
    case LEG_REALIGN:    legToDeg = 0.0f;             break;
    default: break;
  }

  if (l != LEG_DONE) {
    Serial.print(F("# leg ")); Serial.print(LEG_NAMES[l]);
    Serial.print(F(": heading ")); Serial.print(legFromDeg, 1);
    Serial.print(F(" -> "));       Serial.print(legToDeg, 1);
    Serial.print(F(" deg, lateral ")); Serial.print(lateralMm, 0);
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
  Serial.println(F("# ===== S-CURVE BYPASS (right) ====="));
  beginLeg(LEG_CURVE_OUT);
}

void finishAvoidance() {
  const uint32_t elapsed = millis() - avoidStartMs;
  if (resumeState == ST_DRIVING) stateStartMs += elapsed;   // detour must not eat a 3 s leg

  robotState = resumeState;
  for (uint8_t i = 0; i < 3; i++) usBuf[i] = 999.0f;
  obstacleCm = 999.0f;
  obstacleNear = false;
  resetDriveController();
  lastControlMs = millis();

  Serial.print(F("# ===== BYPASS DONE in ")); Serial.print(elapsed);
  Serial.print(F(" ms, lateral error ")); Serial.print(lateralMm, 0);
  Serial.print(F(" mm, heading ")); Serial.print(headingDeg, 1);
  Serial.println(F(" deg ====="));
  Serial.println(F("# line holding will steer out what is left"));
}

// Every exit test is on MEASURED position. That is the whole point.
bool legComplete() {
  const float legDist = odometerMm - legStartOdo;
  switch (leg) {
    case LEG_CURVE_OUT:  return lateralMm <= -(SIDE_OFFSET_MM - 40.0f);
    case LEG_PASS:       return (routeMm - legStartRoute) >= PASS_MM;
    case LEG_CURVE_BACK: return lateralMm >= -NEAR_LINE_MM;
    case LEG_REALIGN:    return legDist >= RAMP_MM || fabs(headingDeg) < 3.0f;
    default:             return true;
  }
}

void updateAvoidance(uint32_t now, float dt) {
  if (safetyStopActive) { stopMotors(); return; }

  const float legDist = odometerMm - legStartOdo;
  const bool overrun = (legDist >= LEG_MAX_MM) || (now - legStartMs >= LEG_TIMEOUT_MS);
  if (overrun) {
    Serial.print(F("# leg ")); Serial.print(LEG_NAMES[leg]);
    Serial.println(F(" hit its limit - moving on"));
  }

  if (legComplete() || overrun) {
    if (leg >= LEG_REALIGN) { leg = LEG_DONE; finishAvoidance(); return; }
    beginLeg((uint8_t)(leg + 1));
    return;
  }

  // Blend the heading target over RAMP_MM, so the turn is a smooth arc rather
  // than a step the controller has to chase.
  const float k = constrain(legDist / RAMP_MM, 0.0f, 1.0f);
  driveHeading(AVOID_SPEED, legFromDeg + (legToDeg - legFromDeg) * k, dt);
}

// -------------------- SPEED vs DISTANCE ---------------------
float speedForObstacle() {
  if (obstacleCm >= SLOW_DIST_CM)  return CRUISE_SPEED;
  if (obstacleCm <= AVOID_DIST_CM) return SLOWEST_SPEED;
  const float f = (obstacleCm - AVOID_DIST_CM) / (SLOW_DIST_CM - AVOID_DIST_CM);
  return SLOWEST_SPEED + f * (CRUISE_SPEED - SLOWEST_SPEED);
}

// -------------------- TURN CALIBRATION TEST -----------------
float    turnTargetDeg = 0.0f;
uint32_t turnStartMs   = 0;
uint32_t turnStopMs    = 0;
bool     turnStopping  = false;

// ============================================================
// MOTOR CHARACTERISATION  ('m')
// ============================================================
// Holds both wheels at the SAME commanded speed with the HEADING CONTROLLER
// SWITCHED OFF, at three speeds in turn, and reports the PWM each wheel needed.
// With the heading loop off, PWM_L and PWM_R are the feedforward curve itself
// rather than the feedforward plus a steering correction - which is why this
// cannot be read off a normal run.
//
// The robot WILL curve, because nothing is steering it. That is expected.
// Give it about a metre of clear floor. Nine seconds. 'x' aborts.
const float    MT_LEVELS[3]  = { 120.0f, 180.0f, 240.0f };
const uint32_t MT_SETTLE_MS  = 500;   // ignore the acceleration transient
const uint32_t MT_SAMPLE_MS  = 600;   // then average over this

uint8_t  avoidConfirm = 0;      // consecutive pings below AVOID_DIST_CM
uint8_t  mtIndex = 0;
uint32_t mtStepStartMs = 0;
float    mtSumPwmL = 0.0f, mtSumPwmR = 0.0f, mtSumVL = 0.0f, mtSumVR = 0.0f;
uint16_t mtCount = 0;
float    mtVL[3], mtVR[3], mtPL[3], mtPR[3];

void startMotorTest() {
  stopMotors();
  resetDriveController();
  resetOdometry();
  autoStartArmed = false;
  mtIndex = 0;
  mtStepStartMs = millis();
  mtSumPwmL = mtSumPwmR = mtSumVL = mtSumVR = 0.0f;
  mtCount = 0;
  robotState = ST_MOTORTEST;

  Serial.println();
  Serial.println(F("# ===== MOTOR CHARACTERISATION ====="));
  Serial.println(F("# both wheels held at the same speed, NO steering."));
  Serial.println(F("# it will curve - that is normal. ~1 m of floor needed."));
  Serial.println(F("# LEVEL,TARGET,VL,VR,PWM_L,PWM_R"));
}

// Least squares fit of pwm against speed over the three points:
//   pwm = offset + slope * speed
void fitFF(const float *v, const float *pw, float &offset, float &slope) {
  float sv = 0.0f, sp = 0.0f;
  for (uint8_t i = 0; i < 3; i++) { sv += v[i]; sp += pw[i]; }
  const float mv = sv / 3.0f, mp = sp / 3.0f;
  float num = 0.0f, den = 0.0f;
  for (uint8_t i = 0; i < 3; i++) {
    num += (v[i] - mv) * (pw[i] - mp);
    den += (v[i] - mv) * (v[i] - mv);
  }
  slope  = (den > 0.01f) ? (num / den) : 0.0f;
  offset = mp - slope * mv;
}

void reportMotorTest() {
  stopMotors();
  robotState = ST_IDLE;

  float offL, slopeL, offR, slopeR;
  fitFF(mtVL, mtPL, offL, slopeL);
  fitFF(mtVR, mtPR, offR, slopeR);

  Serial.println(F("#"));
  Serial.println(F("# ---- RESULT: paste these into the TUNING BLOCK ----"));
  Serial.print(F("# const float FF_OFFSET_L = ")); Serial.print(offL, 1);  Serial.println(F("f;"));
  Serial.print(F("# const float FF_OFFSET_R = ")); Serial.print(offR, 1);  Serial.println(F("f;"));
  Serial.print(F("# const float FF_SLOPE_L  = ")); Serial.print(slopeL, 4); Serial.println(F("f;"));
  Serial.print(F("# const float FF_SLOPE_R  = ")); Serial.print(slopeR, 4); Serial.println(F("f;"));
  Serial.println(F("#"));

  // A sanity check on the result, so a bad run is not pasted in by mistake.
  if (slopeL <= 0.0f || slopeR <= 0.0f) {
    Serial.println(F("# !! a slope came out zero or negative - the run was too short,"));
    Serial.println(F("#    a wheel was off the ground, or an encoder is not counting."));
  } else {
    const float ratio = (slopeL > slopeR) ? (slopeL / slopeR) : (slopeR / slopeL);
    if (ratio > 1.25f) {
      Serial.println(F("# note: the two SLOPES differ by more than 25 %. For two motors"));
      Serial.println(F("#   of one type that is unusual - suspect a dragging wheel or an"));
      Serial.println(F("#   encoder miscounting on the wheel with the higher slope."));
    }
    Serial.print(F("# friction difference (offset L-R): "));
    Serial.print(offL - offR, 1);
    Serial.println(F(" PWM  <- this is the real asymmetry"));
    Serial.print(F("# speed ceiling these imply, with the steering reserve: "));
    const float cl = ((float)PWM_MAX - STEER_RESERVE_PWM - offL) / slopeL;
    const float cr = ((float)PWM_MAX - STEER_RESERVE_PWM - offR) / slopeR;
    Serial.print(min(cl, cr), 0); Serial.println(F(" mm/s"));
  }
  Serial.println(F("# ================================================"));
}

void updateMotorTest(uint32_t now, float dt) {
  const float target = MT_LEVELS[mtIndex];
  const uint32_t elapsed = now - mtStepStartMs;

  // No heading term at all: each wheel simply holds the same speed.
  pwmL = calculatePI(target, velocityL, integralL, dt, FF_OFFSET_L, FF_SLOPE_L);
  pwmR = calculatePI(target, velocityR, integralR, dt, FF_OFFSET_R, FF_SLOPE_R);
  driveMotor(PIN_PWM_L, PIN_DIR_L, LEFT_MOTOR_INVERTED, pwmL);
  driveMotor(PIN_PWM_R, PIN_DIR_R, RIGHT_MOTOR_INVERTED, pwmR);

  if (elapsed > MT_SETTLE_MS) {
    mtSumPwmL += pwmL; mtSumPwmR += pwmR;
    mtSumVL   += velocityL; mtSumVR += velocityR;
    mtCount++;
  }

  if (elapsed >= MT_SETTLE_MS + MT_SAMPLE_MS) {
    if (mtCount > 0) {
      mtPL[mtIndex] = mtSumPwmL / mtCount;
      mtPR[mtIndex] = mtSumPwmR / mtCount;
      mtVL[mtIndex] = mtSumVL   / mtCount;
      mtVR[mtIndex] = mtSumVR   / mtCount;
    } else {
      mtPL[mtIndex] = mtPR[mtIndex] = mtVL[mtIndex] = mtVR[mtIndex] = 0.0f;
    }

    Serial.print(F("MT,")); Serial.print(mtIndex);
    Serial.print(F(",")); Serial.print(target, 0);
    Serial.print(F(",")); Serial.print(mtVL[mtIndex], 1);
    Serial.print(F(",")); Serial.print(mtVR[mtIndex], 1);
    Serial.print(F(",")); Serial.print(mtPL[mtIndex], 1);
    Serial.print(F(",")); Serial.println(mtPR[mtIndex], 1);

    mtIndex++;
    mtSumPwmL = mtSumPwmR = mtSumVL = mtSumVR = 0.0f;
    mtCount = 0;
    mtStepStartMs = now;

    if (mtIndex >= 3) reportMotorTest();
  }
}

void startTurnTest(float targetDeg) {
  stopMotors();
  resetDriveController();
  resetOdometry();                 // zeroes BOTH headings and the odometry
  autoStartArmed = false;          // do not let a mission start mid-test
  turnTargetDeg = targetDeg;
  turnStartMs = millis();
  turnStopping = false;
  robotState = ST_TURNTEST;

  Serial.println();
  Serial.println(F("# ===== TURN CALIBRATION TEST ====="));
  Serial.print(F("# pivoting "));
  Serial.print(targetDeg, 0);
  Serial.println(F(" deg. WHEELS MUST BE ON THE FLOOR."));
  Serial.println(F("# the gyro decides when to stop; the encoders are then compared"));
}

void reportTurnTest() {
  const float g = headingDeg;        // gyro: the reference
  const float e = headingEncDeg;     // encoders, using the assumed track width

  Serial.println();
  Serial.println(F("# ----- RESULT -----"));
  Serial.print(F("#   gyro heading     ")); Serial.print(g, 2); Serial.println(F(" deg   (reference)"));
  Serial.print(F("#   encoder heading  ")); Serial.print(e, 2); Serial.println(F(" deg"));
  Serial.print(F("#   assumed track    ")); Serial.print(TRACK_WIDTH_MM, 1); Serial.println(F(" mm"));

  if (!gyroOk) {
    Serial.println(F("#   no gyro - nothing to compare against"));
  } else if (fabs(g) < 10.0f) {
    Serial.println(F("#   gyro barely moved - did the robot actually turn?"));
  } else if (fabs(e) < 1.0f) {
    Serial.println(F("#   encoder heading is ~0: the wheels did not roll."));
    Serial.println(F("#   put the robot ON THE FLOOR and run this again."));
  } else {
    // dTheta_enc  = (dR - dL) / TRACK_ASSUMED
    // dTheta_true = (dR - dL) / TRACK_TRUE
    //   => TRACK_TRUE = TRACK_ASSUMED * (dTheta_enc / dTheta_true)
    const float ratio = e / g;
    const float suggested = TRACK_WIDTH_MM * ratio;
    Serial.print(F("#   ratio enc/gyro   ")); Serial.println(ratio, 4);
    Serial.print(F("#   suggested TRACK_WIDTH_MM = ")); Serial.println(suggested, 1);
    const float errPct = (ratio - 1.0f) * 100.0f;
    Serial.print(F("#   current value is off by "));
    Serial.print(errPct, 1);
    Serial.println(F(" %"));
    if (fabs(errPct) < 3.0f) {
      Serial.println(F("#   under 3 % - leave TRACK_WIDTH_MM as it is"));
    } else {
      Serial.println(F("#   run it twice more and take the middle value before changing it"));
      Serial.println(F("#   (a pivot scrubs the wheels, so this reads slightly high)"));
    }
  }
  Serial.println(F("# =================================="));
  Serial.println();

  robotState = ST_IDLE;
}

void updateTurnTest(uint32_t now, float dt) {
  // Coasting to a halt before reading, so the final heading includes the coast.
  if (turnStopping) {
    stopMotors();
    if (now - turnStopMs >= TURN_TEST_SETTLE_MS) reportTurnTest();
    return;
  }

  const bool reached = (turnTargetDeg > 0.0f) ? (headingDeg >= turnTargetDeg)
                                              : (headingDeg <= turnTargetDeg);
  const bool timeout  = (now - turnStartMs >= TURN_TEST_TIMEOUT_MS);
  const bool runaway  = fabs(headingDeg) > fabs(turnTargetDeg) * 2.0f + 20.0f;

  if (reached || timeout || runaway) {
    if (timeout) Serial.println(F("# turn test timed out - are the wheels free to turn?"));
    if (runaway) Serial.println(F("# turn test overshot badly - stopping"));
    stopMotors();
    turnStopping = true;
    turnStopMs = now;
    return;
  }

  // Pivot in place. A left (positive) turn runs the left wheel backwards.
  const int8_t sL = (turnTargetDeg > 0.0f) ? -1 : +1;
  const int8_t sR = (turnTargetDeg > 0.0f) ? +1 : -1;

  // Crawl over the last few degrees so the coast after braking is small.
  const float remaining = fabs(turnTargetDeg - headingDeg);
  const float spd = (remaining < TURN_TEST_SLOW_DEG) ? TURN_TEST_CRAWL : TURN_TEST_SPEED;

  const int magL = calculatePI(spd, fabs(velocityL), integralL, dt, FF_OFFSET_L, FF_SLOPE_L);
  const int magR = calculatePI(spd, fabs(velocityR), integralR, dt, FF_OFFSET_R, FF_SLOPE_R);

  pwmL = sL * magL;
  pwmR = sR * magR;
  driveMotor(PIN_PWM_L, PIN_DIR_L, LEFT_MOTOR_INVERTED, pwmL);
  driveMotor(PIN_PWM_R, PIN_DIR_R, RIGHT_MOTOR_INVERTED, pwmR);
}

// -------------------- FAULT ---------------------------------
// Stop, hold still, and print enough to diagnose it afterwards. Recovery is
// deliberately manual: a fault means something happened that the robot did not
// expect, so a person should look before it drives again. 'w' restarts.
void enterFault(const __FlashStringHelper *why) {
  stopMotors();
  integralL = 0.0f; integralR = 0.0f;
  robotState = ST_FAULT;

  Serial.println();
  Serial.print(F("# FAULT: "));
  Serial.println(why);
  Serial.print(F("#   heading "));   Serial.print(headingDeg, 1);
  Serial.print(F(" deg, lateral ")); Serial.print(lateralMm, 0);
  Serial.print(F(" mm, route "));    Serial.print(routeMm, 0);
  Serial.println(F(" mm"));
  Serial.print(F("#   wheel speeds ")); Serial.print(velocityL, 0);
  Serial.print(F(" / "));               Serial.print(velocityR, 0);
  Serial.print(F(" mm/s, pwm "));       Serial.print(pwmL);
  Serial.print(F(" / "));               Serial.println(pwmR);
  Serial.println(F("#   motors stopped. Check the robot, then press w to restart."));
  Serial.println();
}

// Only called from normal driving, where the commanded heading stays small.
bool runawayDetected() {
  if (fabs(headingDeg) > MAX_HEADING_OFF_DEG) {
    enterFault(F("heading more than 45 deg off the route"));
    return true;
  }
  if (fabs(lateralMm) > MAX_LATERAL_OFF_MM) {
    enterFault(F("more than 600 mm sideways off the line"));
    return true;
  }
  return false;
}

// -------------------- LEDS ----------------------------------
void updateLeds(uint32_t now) {
  bool g = false, r = false, y = false;

  if (robotState == ST_FAULT) {
    // Blinking red+yellow, so a fault is distinguishable at a glance from the
    // steady red+yellow of a safety stop.
    const bool on = ((now / 200) % 2) == 0;
    r = on; y = on;
  }
  else if (safetyStopActive)         { r = true; y = true; }
  else if (robotState == ST_AVOID)   { y = true; }
  else if (robotState == ST_TURNTEST){ y = true; }
  else if (robotState == ST_MOTORTEST){ y = true; r = true; }
  else if (robotState == ST_STOPPED) { r = true; }
  else if (robotState == ST_DRIVING || robotState == ST_CRUISE) {
    g = true;
    if (obstacleNear) y = true;
  } else {
    uint32_t period = IDLE_BLINK_MS;
    const uint32_t waited = now - armedAtMs;
    if (autoStartArmed && waited < AUTOSTART_MS &&
        (AUTOSTART_MS - waited) <= FINAL_WARNING_MS) period = IDLE_BLINK_FAST_MS;
    g = ((now / period) % 2) == 0;
  }

  digitalWrite(PIN_LED_DRIVE, g ? HIGH : LOW);
  digitalWrite(PIN_LED_STOP,  r ? HIGH : LOW);
  digitalWrite(PIN_LED_AVOID, y ? HIGH : LOW);
}

void ledsAllOn() {
  digitalWrite(PIN_LED_DRIVE, HIGH);
  digitalWrite(PIN_LED_STOP,  HIGH);
  digitalWrite(PIN_LED_AVOID, HIGH);
}

// -------------------- SEQUENCE ------------------------------
void startSequence() {
  stopMotors();
  completedStops = 0;
  safetyStopActive = false;
  obstacleNear = false;
  avoidConfirm = 0;
  for (uint8_t i = 0; i < 3; i++) usBuf[i] = 999.0f;
  obstacleCm = 999.0f;

  resetDriveController();
  resetOdometry();                 // this direction becomes "straight ahead"

  robotState = ST_DRIVING;
  stateStartMs = millis();
  lastControlMs = stateStartMs;

  Serial.println(F("# run started: 3 x (drive 3 s, stop 1 s), then continue"));
}

void cancelSequence() {
  if (autoStartArmed) { autoStartArmed = false; Serial.println(F("# auto-start cancelled")); }
  if (robotState == ST_TURNTEST) { turnStopping = false; Serial.println(F("# turn test aborted")); }
  if (robotState == ST_MOTORTEST) { Serial.println(F("# motor characterisation aborted")); }
  stopMotors();
  integralL = 0.0f; integralR = 0.0f;
  cmdSpeed = 0.0f;
  robotState = ST_IDLE;
  completedStops = 0;
  safetyStopActive = false;
  obstacleNear = false;
  avoidConfirm = 0;
  velocityL = 0.0f; velocityR = 0.0f;
  Serial.println(F("# stopped"));
}

// Re-measure the gyro bias while the robot is standing still at a scheduled
// stop. Bias drifts as the chip warms, and a drifting bias integrates directly
// into heading error over a 4.4 m run.
void collectBiasSample(uint32_t now) {
  if (!gyroOk) return;
  if (now - stateStartMs < BIAS_SETTLE_MS) return;    // wait for the rocking to stop
  biasSum += readGyroZRaw();
  biasCount++;
}

void applyBiasUpdate() {
  if (!gyroOk || biasCount < 20) { biasSum = 0; biasCount = 0; return; }

  const float fresh = (float)biasSum / (float)biasCount;
  biasSum = 0; biasCount = 0;

  if (fabs(fresh - gyroZOffset) > BIAS_MAX_STEP) {
    Serial.println(F("# gyro bias sample rejected - robot was not still"));
    return;
  }
  const float updated = gyroZOffset + BIAS_BLEND * (fresh - gyroZOffset);
  Serial.print(F("# gyro bias ")); Serial.print(gyroZOffset, 1);
  Serial.print(F(" -> "));         Serial.println(updated, 1);
  gyroZOffset = updated;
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
    biasSum = 0; biasCount = 0;
    Serial.print(F("# stop ")); Serial.print(completedStops);
    Serial.println(F(" of 3"));
  }
  else if (robotState == ST_STOPPED && now - stateStartMs >= STOP_DURATION_MS) {
    applyBiasUpdate();             // free calibration, courtesy of the 1 s stop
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
  if (robotState == ST_FAULT) { safetyStopActive = false; return; }

  const bool driving = (robotState == ST_DRIVING || robotState == ST_CRUISE);

  // The sensor is only meaningful when it faces along the robot's path: while
  // driving, and on the forward PASS leg. During the curve legs it points off
  // to the side, where what it sees is not in the way.
  const bool sensorUseful = driving || (robotState == ST_AVOID && leg == LEG_PASS);
  if (!sensorUseful) { safetyStopActive = false; return; }

  if (!safetyStopActive && obstacleCm <= SAFETY_STOP_CM) {
    safetyStopActive = true;
    safetyStopStartMs = now;
    stopMotors();
    resetDriveController();
    Serial.println(F("# SAFETY STOP - under 15 cm"));
  } else if (safetyStopActive && obstacleCm >= SAFETY_RESUME_CM) {
    safetyStopActive = false;
    if (robotState == ST_DRIVING) stateStartMs += (now - safetyStopStartMs);
    resetDriveController();
    lastControlMs = now;
    Serial.println(F("# safety stop cleared"));
  }

  if (!driving || safetyStopActive) return;

  if (!obstacleNear && obstacleCm <= SLOW_DIST_CM) {
    obstacleNear = true;
    Serial.print(F("# obstacle at ")); Serial.print(obstacleCm, 0);
    Serial.println(F(" cm - slowing"));
  } else if (obstacleNear && obstacleCm >= CLEAR_DIST_CM) {
    obstacleNear = false;
    Serial.println(F("# path clear - full speed"));
  }

  // Commit to a bypass only on CONSECUTIVE confirmations, and only once the
  // robot is clear of the start line. Any single ping above the threshold
  // resets the count, so a transient cannot accumulate.
  if (obstacleCm <= AVOID_DIST_CM) {
    if (avoidConfirm < 255) avoidConfirm++;
  } else {
    avoidConfirm = 0;
  }

  if (avoidConfirm >= OBSTACLE_CONFIRM_PINGS) {
    if (routeMm >= BYPASS_ARM_MM) {
      Serial.print(F("# obstacle confirmed at "));
      Serial.print(obstacleCm, 1);
      Serial.print(F(" cm after "));
      Serial.print(avoidConfirm);
      Serial.println(F(" pings - starting bypass"));
      avoidConfirm = 0;
      beginAvoidance();
    } else {
      // Say so, rather than silently ignoring it - if this prints at the start
      // of every run, the sensor is seeing the floor and needs re-aiming.
      Serial.print(F("# !! something at "));
      Serial.print(obstacleCm, 1);
      Serial.print(F(" cm but only "));
      Serial.print(routeMm, 0);
      Serial.println(F(" mm into the route - IGNORED, check the sensor aim"));
      avoidConfirm = 0;
    }
  }
}

// -------------------- SERIAL --------------------------------
void handleSerial() {
  while (Serial.available()) {
    const char c = Serial.read();
    switch (c) {
      case 'w': case 'W': autoStartArmed = false; startSequence(); break;
      case 'x': case 'X': case ' ': cancelSequence(); break;
      case '+': case '=':
        CRUISE_SPEED = min(MAX_WHEEL_SPEED, CRUISE_SPEED + 10.0f);
        Serial.print(F("# cruise speed ")); Serial.println(CRUISE_SPEED);
        break;
      case '-': case '_':
        CRUISE_SPEED = max(40.0f, CRUISE_SPEED - 10.0f);
        Serial.print(F("# cruise speed ")); Serial.println(CRUISE_SPEED);
        break;
      case 'r': case 'R':
        noInterrupts(); ticksL = 0; ticksR = 0; interrupts();
        resetOdometry(); resetDriveController();
        Serial.println(F("# counts, heading and odometry reset"));
        break;
      case 'g': case 'G':
        if (gyroOk && robotState == ST_IDLE) {
          Serial.println(F("# re-measuring gyro bias - keep the robot STILL"));
          ledsAllOn();
          gyroZOffset = measureGyroBias(GYRO_CAL_SAMPLES);
          headingDeg = 0.0f;
          Serial.print(F("# gyro bias = ")); Serial.println(gyroZOffset, 1);
        } else {
          Serial.println(F("# 'g' only works when idle, with a working gyro"));
        }
        break;
      case 'k': case 'K':
        if (robotState == ST_IDLE || robotState == ST_FAULT) startTurnTest(+TURN_TEST_DEG);
        else Serial.println(F("# press x first - 'k' only runs from idle"));
        break;
      case 'l': case 'L':
        if (robotState == ST_IDLE || robotState == ST_FAULT) startTurnTest(-TURN_TEST_DEG);
        else Serial.println(F("# press x first - 'l' only runs from idle"));
        break;
      case 'm': case 'M':
        if (robotState == ST_IDLE || robotState == ST_FAULT) startMotorTest();
        else Serial.println(F("# press x first - the robot must be stopped"));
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

  const uint32_t waited = now - armedAtMs;
  if (waited >= AUTOSTART_MS) {
    autoStartArmed = false;
    Serial.println(F("# AUTO-START"));
    startSequence();
    return;
  }
  const uint8_t remaining = (uint8_t)((AUTOSTART_MS - waited + 999UL) / 1000UL);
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
    case ST_FAULT:   Serial.print(F("FAULT"));   break;
    case ST_TURNTEST: Serial.print(F("TURNTEST")); break;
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

  pinMode(PIN_ENC_L_A, INPUT); pinMode(PIN_ENC_L_B, INPUT);
  pinMode(PIN_ENC_R_A, INPUT); pinMode(PIN_ENC_R_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrRight, CHANGE);

  pinMode(TRIG_PIN, OUTPUT); pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  Serial.println();
  Serial.println(F("# TI-RSLK MAX - stage 6, gyro-assisted S-curve bypass"));

  // All three LEDs on means "do not touch me, I am calibrating".
  ledsAllOn();
  Serial.println(F("# calibrating gyro - KEEP THE ROBOT PERFECTLY STILL"));
  gyroOk = initIMU();

  if (gyroOk) {
    Serial.print(F("# MPU-6050 OK, bias = ")); Serial.println(gyroZOffset, 1);
    Serial.println(F("# heading from GYRO, distance from ENCODERS"));
  } else {
    Serial.println(F("# !! MPU-6050 NOT FOUND - check SDA A4, SCL A5, VCC 5V, GND"));
    Serial.println(F("# falling back to encoder-derived heading (less accurate)"));
  }

  const uint32_t now = millis();
  lastControlMs = now; lastTelemetryMs = now; lastPingMs = now;
  armedAtMs = now;                 // the countdown starts now, after calibration
  resetDriveController();
  resetOdometry();

  // Work out the bypass from the measured obstacle and robot sizes, so that
  // changing AVOID_DIST_CM cannot leave the manoeuvre too short to clear the
  // obstacle's rear. Printed, so the numbers in use are never a guess.
  curveFwdMm = SIDE_OFFSET_MM / tan(CURVE_ANGLE_DEG / DEG_PER_RAD) + RAMP_MM * 0.5f;
  if (PASS_MM_MANUAL > 0.0f) {
    PASS_MM = PASS_MM_MANUAL;
  } else {
    const float needed = AVOID_DIST_CM * 10.0f + OBSTACLE_DEPTH_MM + SENSOR_TO_REAR_MM;
    PASS_MM = max(250.0f, needed - curveFwdMm);
  }

  Serial.print(F("# bypass: side offset ")); Serial.print(SIDE_OFFSET_MM, 0);
  Serial.print(F(" mm, curve ")); Serial.print(curveFwdMm, 0);
  Serial.print(F(" mm, pass ")); Serial.print(PASS_MM, 0);
  if (PASS_MM_MANUAL > 0.0f) Serial.print(F(" (manual)"));
  Serial.print(F(", total forward "));
  Serial.print(2.0f * curveFwdMm + PASS_MM, 0); Serial.println(F(" mm"));
  Serial.print(F("# clearance alongside the obstacle: "));
  Serial.print(SIDE_OFFSET_MM - ROBOT_HALF_WIDTH_MM - OBSTACLE_WIDTH_MM * 0.5f, 0);
  Serial.println(F(" mm"));

  Serial.print(F("# wheel speed ceiling with steering reserve: "));
  Serial.print(MAX_WHEEL_SPEED, 0); Serial.println(F(" mm/s"));
  if (CRUISE_SPEED > MAX_WHEEL_SPEED - 30.0f) {
    Serial.println(F("# !! CRUISE_SPEED is near the PWM ceiling - steering will be weak."));
    Serial.println(F("#    Lower CRUISE_SPEED, or raise PWM_MAX (max 170)."));
  }

  Serial.print(F("# slow at "));        Serial.print(SLOW_DIST_CM, 0);
  Serial.print(F(" cm, bypass at "));   Serial.print(AVOID_DIST_CM, 0);
  Serial.print(F(" cm, safety stop at ")); Serial.print(SAFETY_STOP_CM, 0);
  Serial.println(F(" cm"));
  Serial.println(F("# CHECK FIRST: turn the robot LEFT by hand - HEAD_G must RISE."));
  Serial.println(F("#   if it falls, set GYRO_Z_INVERTED = true"));
  if (AUTOSTART_MS > 0) {
    Serial.print(F("# AUTO-START: the robot drives off by itself in "));
    Serial.print(AUTOSTART_MS / 1000); Serial.println(F(" s. Press x to cancel."));
  }
  Serial.print(F("# runaway guards: stop if heading exceeds "));
  Serial.print(MAX_HEADING_OFF_DEG, 0);
  Serial.print(F(" deg or lateral exceeds "));
  Serial.print(MAX_LATERAL_OFF_MM, 0);
  Serial.println(F(" mm"));
  Serial.println(F("# w start | x stop | +/- speed | r reset | g re-zero gyro | p telemetry"));
  Serial.println(F("# m = MEASURE THE MOTORS (do this first - it fixes one wheel"));
  Serial.println(F("#     pulling harder than the other). ~1 m of floor, 9 s."));
  Serial.println(F("# k = pivot 90 deg LEFT, l = 90 deg RIGHT, to measure the track width"));
  Serial.println(F("#     (wheels must be ON THE FLOOR for those two)"));
}

// -------------------- LOOP ----------------------------------
void loop() {
  handleSerial();

  // Gyro first and every pass, on its own micros() clock: heading stays
  // accurate even though the control loop only runs at 20 Hz.
  updateGyro();

  uint32_t now = millis();
  updateAutoStart(now);
  updateUltrasonic(now);
  updateObstacleResponse(now);

  if (robotState == ST_STOPPED) collectBiasSample(now);

  if (now - lastControlMs >= CONTROL_INTERVAL_MS) {
    const float dt = (now - lastControlMs) / 1000.0f;
    lastControlMs = now;

    const long l = readTicks(ticksL), r = readTicks(ticksR);
    velocityL = ((l - previousTicksL) * MM_PER_TICK) / dt;
    velocityR = ((r - previousTicksR) * MM_PER_TICK) / dt;
    previousTicksL = l; previousTicksR = r;

    updateOdometry();              // runs in every state, so position stays right

    if (safetyStopActive) {
      stopMotors();
    } else if (robotState == ST_MOTORTEST) {
      updateMotorTest(now, dt);
    } else if (robotState == ST_TURNTEST) {
      updateTurnTest(now, dt);
    } else if (robotState == ST_AVOID) {
      updateAvoidance(now, dt);
    } else {
      updateSequence(now);
      if (robotState == ST_DRIVING || robotState == ST_CRUISE) {
        // Guard first: if the robot is badly off course, stop rather than
        // trying to drive back onto the line.
        if (!runawayDetected()) {
          driveHeading(speedForObstacle(), lineHoldHeading(), dt);
        }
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
    Serial.print(F(",LEG,"));    Serial.print(robotState == ST_AVOID ? LEG_NAMES[leg] : "-");
    Serial.print(F(",DIST_CM,"));
    if (obstacleCm > 400.0f) Serial.print(F("none")); else Serial.print(obstacleCm, 1);
    Serial.print(F(",HEAD_G,")); Serial.print(headingDeg, 1);      // gyro, used by control
    Serial.print(F(",HEAD_E,")); Serial.print(headingEncDeg, 1);   // encoders, cross-check
    Serial.print(F(",ROUTE,"));  Serial.print(routeMm, 0);
    Serial.print(F(",LAT,"));    Serial.print(lateralMm, 0);
    Serial.print(F(",VL,"));     Serial.print(velocityL, 0);
    Serial.print(F(",VR,"));     Serial.print(velocityR, 0);
    Serial.print(F(",PWM_L,"));  Serial.print(pwmL);
    Serial.print(F(",PWM_R,"));  Serial.print(pwmR);
    Serial.print(F(",GYRO,"));   Serial.println(gyroOk ? 1 : 0);
  }
}

// ============================================================
// BRINGING THIS UP - in order, do not skip
//
// 1. WIRE THE IMU.  VCC->5V, GND->GND, SDA->A4, SCL->A5, AD0->GND.
//    Mount it flat, Z up, screwed down, away from the motors. A loose IMU
//    picks up vibration and the heading wanders.
//
// 2. CHECK THE SIGN.  Upload, keep still through calibration, then turn the
//    whole robot LEFT by hand. HEAD_G must INCREASE. If it decreases, set
//    GYRO_Z_INVERTED = true. Everything downstream depends on this.
//
// 3. CHECK FOR DRIFT.  Leave the robot still for 60 s and watch HEAD_G. It
//    should stay within about 1 degree. More than that means the bias is off:
//    press 'g' to re-measure, and check nothing is vibrating.
//
// 4. CROSS-CHECK THE TRACK WIDTH.  Turn the robot through a known angle by
//    hand - 90 degrees against a table edge - and compare HEAD_G with HEAD_E.
//    HEAD_G is the truth here. If HEAD_E reads 95 when HEAD_G reads 90, then
//    TRACK_WIDTH_MM is about 5 % off; scale it by 90/95 and the two will agree.
//    The robot is calibrating itself with this, which is only possible because
//    there are now two independent heading sources.
//
// 5. TUNE THE HEADING GAINS, wheels on blocks first, then on the floor.
//      HEAD_G oscillates about 0            -> KP_HEAD too high, KD_HEAD too low
//      HEAD_G drifts, never pulled back     -> KP_HEAD too low
//      the robot visibly wags while driving -> lower KP_HEAD, raise KD_HEAD
//    One gain at a time, roughly 30 % per step.
//
// 6. LINE HOLDING.  Start the robot deliberately 100 mm to one side of a chalk
//    line. It should converge within about a metre. Too slow -> raise
//    K_LAT_DEG_PER_MM. Weaving side to side -> lower it, or lower MAX_LAT_DEG.
//
// 7. DRY-RUN THE BYPASS WITH NO CONE, on a chalk line. The serial log prints
//    "lateral error" at the end; aim for under 50 mm. Then a cardboard box,
//    then the real cone.
//
// ============================================================
// IF IT PULLS TO ONE SIDE - DO THIS FIRST
// ============================================================
// STEP 1: PRESS 'm'.  Nine seconds, about a metre of clear floor, and it
// prints the four feedforward numbers measured rather than guessed. Paste them
// into section 7 of the tuning block and re-upload. Do this before touching
// anything else - a wrong feedforward makes one wheel pull harder than the
// other at every speed, and no amount of gain tuning hides it.
//
// STEP 2: only if it still pulls, read ONE telemetry line from the moment it
// is going wrong. The causes look completely different:
//
//   HEAD_G stays near 0 but the robot visibly curves
//     -> the GYRO is lying. Either the bias was captured while the robot was
//        being moved, or the IMU is loose. Press 'x', then 'g' with the robot
//        dead still, and run again. All three LEDs on = calibrating, hands off.
//
//   HEAD_G runs away in the SAME direction as the swerve
//     -> the controller is losing. Check PWM_L / PWM_R: if either is pinned at
//        PWM_MAX the wheel has no authority left. Lower CRUISE_SPEED.
//
//   VL and VR are close but the robot curves anyway
//     -> an ENCODER is dropping counts, so the loop is being told a lie. The
//        wheel whose speed reads LOW is being over-driven and is the one
//        pushing the robot round. Check that encoder's connector, and never
//        enable the internal pull-ups: the encoders output 3.3 V into a 5 V
//        Uno and only clear the HIGH threshold by about 0.3 V.
//
//   LAT grows steadily in one direction with HEAD_G near 0
//     -> the line-holding term is winding up on a false lateral estimate.
//        It will command up to MAX_LAT_DEG of lean the wrong way.
//
// Only once the telemetry looks sane should STEER_TRIM_DEG be touched, and
// then by 0.5 deg at a time. Trim hides a cause; it does not remove one.
//
// ============================================================
// WHAT TO CHANGE FOR WHAT - QUICK REFERENCE
// ============================================================
//   go faster / slower ............ CRUISE_SPEED      (or '+' / '-' live)
//   speed during the bypass ....... AVOID_SPEED
//   slowest speed near the box .... SLOWEST_SPEED
//   start slowing down earlier .... SLOW_DIST_CM
//   start the bypass earlier ...... AVOID_DIST_CM   <- PASS_MM follows it
//   pass further from the box ..... SIDE_OFFSET_MM
//   lean harder into the curve ..... CURVE_ANGLE_DEG
//   shorten the whole manoeuvre ... AVOID_DIST_CM down, then SIDE_OFFSET_MM
//   different obstacle size ....... OBSTACLE_WIDTH_MM / OBSTACLE_DEPTH_MM
//   straighten a persistent pull .. STEER_TRIM_DEG  (read the section above)
//   distance reads wrong .......... COUNTS_PER_REV
//   one wheel lazier than the other FF_SLOPE_L / FF_SLOPE_R
//   gentler move-off .............. SPEED_SLEW_MMPS2 down
//   longer / shorter stops ........ DRIVE_DURATION_MS / STOP_DURATION_MS
//   start delay ................... AUTOSTART_MS   (0 = wait for 'w')
//
// THINGS THAT MOVE TOGETHER
//   AVOID_DIST_CM up        -> PASS_MM up automatically, total travel up
//                              roughly 1 mm per 1 mm of extra trigger
//   SIDE_OFFSET_MM up       -> more clearance, and a longer curve leg
//   CURVE_ANGLE_DEG up      -> gets across sooner, needs more realign room
//   CRUISE_SPEED up         -> watch the boot-time headroom warning; above
//                              about 267 mm/s the steering starts to weaken
//   COUNTS_PER_REV changed  -> re-fit FF_SLOPE_L / FF_SLOPE_R, because the
//                              measured speeds they were fitted to all shift
//
// SWITCHING BACK TO THE COURSEWORK CONE (130 x 130 x 165 mm)
//   OBSTACLE_WIDTH_MM = 130, OBSTACLE_DEPTH_MM = 130, SIDE_OFFSET_MM = 250.
//   PASS_MM re-derives itself; setup() prints the result.
//
// SENSOR HEIGHT - CHECK THIS FOR THE BOX
//   The tissue box is only 120 mm tall against the cone's 165 mm. If the
//   ultrasonic sits higher than about 100 mm above the floor, its beam can
//   pass straight over the box and the robot drives into it with no detection
//   at all. Measure the sensor height; keep it near 60-80 mm.
//
// WHAT CHANGED, AND WHY IT IS BETTER
//   Heading no longer depends on wheel diameter or track width, so a 5 % error
//   in either no longer turns into 45 mm of lateral drift over the pass leg.
//   Distance still comes from the encoders, which are far better at distance
//   than a gyro. Each sensor is used for what it is actually good at.
// ============================================================
