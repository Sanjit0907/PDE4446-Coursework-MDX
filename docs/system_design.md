# System design and justification

Covers the rubric criterion *System design and component selection*. Each choice is given with the
alternatives that were rejected and the numbers behind it. Describes the final program,
`src/stage7_path_bypass/`. Earlier stages are summarised in `docs/development_timeline.md`.

## 1. Interpreting the brief

| Brief wording | Interpretation used | Consequence of being wrong |
|---|---|---|
| "Drive in a straight line along designated route" | Hold the start heading and the start line for the whole route, measured by gyro and wheel odometry | - |
| "Stop three times every three seconds along the route" | **Time-based**: drive 3 s, stop, repeat three times, then continue to the end | Only the timing rule would need to change for distance-based stops |
| "Wait for 1 second on each stop" | A 1000 ms dwell with the wheels braked | - |
| "Detect randomly placed obstacle, reduce the speed, and navigate around it" | Non-contact detection at 50 cm, reduced speed, then a smooth bypass from 33 cm | Contact sensing would fail "detect ... reduce the speed" |
| "Return to the original path and back to its normal travelling speed" | Rejoin the same line (the route line, not a new parallel line) and restore the cruise speed | - |
| "LED indication ... normal driving, stopping, obstacle avoidance" | Three LEDs, with combinations for reduced speed and safety stop | - |
| Route length | At most 3620 mm; set by `ROUTE_LENGTH_MM` | - |
| Obstacle | Tissue box, 100 x 100 x 120 mm, always placed on the route line | A much wider object needs `OBSTACLE_WIDTH_MM` changed |

## 2. Architecture

```
   HC-SR04 ───► distance (100 ms) ──────┐
                                         │
   MPU-6050 ──► yaw rate (I2C) ─► heading│
                                         ├──► state machine ──► speed + steering ──► per-wheel
   encoders ──► tick ISRs (x2) ─► odometry  IDLE / DRIVING /       demands              PI + feedforward
                distance along route,       STOPPED / AVOID /                              │
                offset from route           FINISHED / COMPLETE                            ▼
                                         │                                  PWM + DIR ─► DRV8838 ─► motors
   serial ────► commands / tuning ───────┘                 LEDs ◄── mode
```

| Subsystem | Choice | Reason |
|---|---|---|
| Controller | Arduino Uno | D2 and D3 are external interrupts, exactly what the two encoder A channels need. A4/A5 carry I2C for the gyro. 16 MHz is ample for a 10 Hz control loop. |
| Motor driver | DRV8838 on the chassis board | Already fitted. EN low with nSLEEP high gives a true brake rather than a coast. |
| Wheel sensing | Quadrature encoders, x2 decoding | 0.305 mm per count, and direction is measured rather than assumed. |
| Heading sensing | MPU-6050 gyro (z axis) | Measures the rotation that actually happened, independent of wheel size and wheel slip. |
| Speed control | PI per wheel with speed-scaled feedforward | Corrects motor mismatch, load and battery sag without matched motors. |
| Path control | Planned bypass path + path tracker; line hold on straights | One smooth motion instead of separate turns, and the robot rejoins its original line. |
| Obstacle sensing | Single fixed forward-facing HC-SR04 | Adequate for a box on the route line; a scanning servo was ruled out. |
| Behaviour | Non-blocking `millis()` state machine | A `delay()` would freeze the control loop, the encoder reads and the serial interface. |

## 3. Heading: why the gyro owns it

Wheel odometry gives heading as `(distR - distL) / track`. That is exact only if both wheels have
exactly the same effective diameter. A 0.5 % difference (tyre wear, dust, uneven load) is invisible
to the encoders but turns the robot at:

```
Given:   v = 250 mm/s, diameter mismatch 0.5 %, track T = 148 mm
Formula: yaw rate = v * 0.005 / T
         = 250 * 0.005 / 148 = 0.0084 rad/s
Answer:  0.48 deg/s, unseen by the encoders
```

In simulation this bent the route by about 190 mm over 3.6 m. Stage 7 therefore takes heading from
the gyro alone (encoders only if the gyro is not found). Gyro weaknesses are handled directly:

| Gyro weakness | Handling |
|---|---|
| Bias (zero offset) | Measured with the robot on the floor 1.5 s before the start. If the readings spread by more than 150 counts (the robot was moved), it waits 3 s and measures again. |
| Bias drift during the run | Re-learnt during every 1 s stop, once the wheels have been still for 300 ms. |
| Noise | 0.05 deg/s deadband; the MPU's 44 Hz low-pass filter. |
| Left in a bad state by an Arduino reset | I2C bus recovery and a full MPU reset at every start-up; failed reads return the last good value. |

With this, simulated drift stayed within 8-17 mm for wheel mismatches up to 2 %, and within 8 mm
for gyro scale errors of +/-3 %.

## 4. Calculations

**Distance per encoder count**

```
Given:   wheel diameter D = 70 mm, counts per wheel revolution N = 720
Formula: d = pi * D / N = 3.1416 * 70 / 720
Answer:  d = 0.3054 mm per count
```

At 250 mm/s that is 819 counts/s per wheel, about 1640 interrupts per second in total. At 5-10 us
each this is 1-2 % of the processor.

**Counts per revolution - theory and measurement**

```
Theory:  12 counts per motor revolution (both edges of A and B) x 120:1 gearbox = 1440
         channel A, both edges only = 1440 / 2 = 720
Run:     with N = 657 the robot stopped at 3290 mm on a 3620 mm route
         N = 657 x 3620 / 3290 = 723
Answer:  N = 720, confirmed - the robot now stops on the 3620 mm mark
```

**Bypass sideways offset**

```
Given:   axle centre to the robot's furthest point on the side R = 80 mm (measured)
         obstacle half-width = 50 mm, designed clearance C = 65 mm
Formula: offset = R + W/2 + C = 80 + 50 + 65
Answer:  offset = 195 mm from the obstacle's centre line
```

**Bypass trigger distance**

```
Given:   trigger 330 mm (sensor face to box), sensor 85 mm ahead of the axle (measured)
Answer:  axle to the box's near face = 415 mm when the bypass is planned
```

The out-curve is the longest that still clears the near corner, chosen between 420 and 240 mm.

**Shape of each lane change**

```
Profile: y(s) = offset * (6s^5 - 15s^4 + 10s^3),  s = x / length, 0..1
         zero slope AND zero curvature at both ends, so the robot starts and finishes
         each curve without a jerk in steering
Steepest point (s = 0.5): dy/dx = 1.875 * offset / length = 1.875 * 195 / 420 = 0.87
Answer:  maximum heading about 41 degrees on the longest out-curve
```

The back-curve starts as early as possible while keeping 65 mm between the robot (including the
breadboard's 40 mm rear overhang) and the box's far corner, and is 300 mm long by default.

**Braking**

```
Given:   deceleration a = 700 mm/s^2, cruise 250 mm/s, arrival speed 50 mm/s
Scheduled stops (time-based):  v <= a * (time left - 0.20 s)
Finish line (distance-based):  v <= sqrt(50^2 + 2 * a * distance left)
Braking distance from cruise:  (250^2 - 50^2) / (2 * 700) = 43 mm, taking 0.29 s
```

Motors are cut at about 50 mm/s instead of 250 mm/s, so the stops are smooth, and the run is only
about 0.3 s longer in total.

**Gyro scale**

```
Full-scale range +/-500 deg/s -> 65.5 counts per deg/s
Stillness limit 150 counts = 2.3 deg/s spread during the 1 s zero measurement
```

## 5. Control design

### Wheel speed loop (10 Hz)

```
pwm = FF_OFFSET + FF_SLOPE * target + learnt offset + Kp * error + integral(Ki * error)
    = 8 + 0.28 * target + offset + 0.20 * error + I
```

- **Feedforward that scales with speed.** A fixed base PWM suits only one speed (65 suits about
  120 mm/s); at every change of speed it caused a surge. Scaling with the target removes that.
- **Learnt per-motor offset.** Updated slowly during steady cruising, so the weaker motor's extra
  PWM is learnt rather than chased by the integrator.
- **Pull-away limit.** On restart after a stop the target may lead the measured speed by at most
  100 mm/s, with the integrators frozen while limited. Overshoot dropped from about 20 % to 3-7 %.
- **Anti-windup.** Integral clamped to +/-60, PWM clamped to 0-150.

### Line hold on straights

```
target heading = -atan(0.3 * y / (v + 20))   limited to +/-4 deg
turn rate      = 1.5 * (target heading - heading)
speed difference between wheels = turn rate * track + 0.25 * (turn rate - gyro rate) * track
                                  limited to +/-40 mm/s
```

`y` is the sideways offset from the start line. The heading term keeps the robot pointing along
the line; the offset term steers out any drift.

### Path tracker during the bypass

The reference path is the smootherstep curve from section 4. Each control step combines:

- **Curvature feedforward**, read 0.30 s ahead to cover the wheels' response lag;
- **Cross-track correction** (Stanley law, gain 0.8, softening 20 mm/s);
- **Heading correction**, 4.0 per second;
- **Yaw-rate loop** on the gyro, gain 0.25 (above 0.6 the wheels chatter).

The inner wheel is never commanded below 15 % of the speed, so the robot never pivots. The bypass
hands back to the straight drive once the robot is within 15 mm and 2.5 deg of the line.

## 6. Obstacle response

| Measured distance | Behaviour |
|---|---|
| Above 50 cm | Normal speed (250 mm/s) |
| At or below 50 cm (confirmed) | Speed reduced to 130 mm/s; cleared again above 60 cm |
| At or below 33 cm | Bypass planned and started at 140 mm/s |
| At or below 15 cm | Safety stop until the reading is above 20 cm |

The ultrasonic gives distance, not bearing. The box is assumed to be on the route line, limited
to the sensor's +/-15 deg beam. After the bypass the robot rejoins the route line if it started
within 100 mm of it.

The three-second drive timer is paused during the bypass. If the bypass ends with too little time
left to brake, the stop waits up to 0.4 s for the brake ramp rather than cutting the motors at
speed.

## 7. Operating modes and LED indication

| Mode | Green (A0) | Red (A1) | Yellow (A2) |
|---|---|---|---|
| Waiting for the auto-start | Blinking | - | - |
| Normal driving | On | - | - |
| Obstacle detected, reduced speed | On | - | On |
| Avoidance in progress | - | - | On |
| Timed stop | - | On | - |
| Safety stop | - | On | On |
| Route complete | On | - | - |
| Fault | - | Blinking | - |

## 8. Alternatives considered

### Avoidance method

| Method | Smooth | Rejoins the line | Verdict |
|---|---|---|---|
| Timed rectangle | No | Poorly - battery dependent | Rejected |
| Encoder-measured rectangle with pivots (stages 4, 4A) | No - stops and turns on the spot | Adequate | Replaced |
| Odometry S-curve (stage 5) | Yes | Drifts with wheel slip in the curve | Replaced |
| Four chained arc phases with gyro (stage 7B) | Mostly - surges and overshoot at each phase change | Adequate | Replaced |
| **Planned path + tracker with gyro (stage 7)** | Yes - one continuous motion | Yes, within about 2 cm | **Chosen** |
| Rotate-and-probe with the single sensor | No | Yes | Rejected - slow, many stops |
| Servo-scanned ultrasonic | - | - | Ruled out by the project constraints |
| Bumper switches | - | - | Rejected - contact fails the brief |

### Heading source

| Source | Straight-line weakness | Curve weakness | Verdict |
|---|---|---|---|
| Encoders only | Wheel-size difference unseen | Wheel slip and track-width error | Fallback if no gyro |
| Gyro + encoder blend (2 s) | Encoders still dominated slow drift | Good | Used in stage 7 until testing showed the drift |
| **Gyro only, re-zeroed at stops** | Bias, handled as in section 3 | Good | **Chosen** |

## 9. Future work

1. Add a side-facing ultrasonic so passing the obstacle is measured rather than planned, which
   would make the bypass independent of the obstacle's size.
2. Pick the bypass side from a short scan before committing, for obstacles off the route line.
3. Use the kit's bumper switches as a last-resort contact stop.
4. Log runs to an SD card or over Bluetooth, so straight-line deviation can be measured without a
   cable on the robot.
