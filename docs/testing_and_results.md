# Testing and results

Every entry below is a test that was actually run. Rows marked *not yet run* are planned and have
no invented data. Raw serial captures are kept locally; the figures quoted here are copied from
them.

Hardware under test: TI-RSLK MAX chassis, Arduino Uno, MPU-6050, 6 x AA pack.
Firmware: the stage sketches in `src/`. Tests T0 to T4 were run on stages 0 to 2. The stage 7 run
log below covers the final program, `src/stage7_path_bypass/`.
Serial: 115200 baud.

## Summary

| # | Test | Setup | Result | Verdict |
|---|---|---|---|---|
| T0 | Motor direction and encoder counting | Wheels lifted, `teleop_test` | Both motors run forward on command. Left encoder counted backwards, corrected with `LEFT_ENC_INVERTED = true` | Pass |
| T1 | PI speed tracking, no load | Wheels lifted, target 120 mm/s | Both wheels held 118-122 mm/s. PWM settled at 28-30. Tick counts within 4 of each other | Pass |
| T2 | PI speed tracking, on the floor | Floor, target 120 mm/s, USB attached | Start transient peaked at 195 mm/s, settled to 119 mm/s within about 8 telemetry samples. Tick counts within 1.4 % | Pass at steady state |
| T3 | Straight-line travel, cable attached | Floor, 3 runs, USB cable routed to the right | Drifted right on all three runs | **Fail** |
| T4 | Straight-line travel, cable removed | Floor, approximately 1 m run | Travelled smoothly and straight. Lateral deviation not measured | Pass, qualitative only |
| T5 | Three-stop sequence timing | Stage 7, full route | Three stops, each after 3 s of driving, each held 1 s. Braking into each stop is smooth since the brake-ramp change | Pass |
| T6 | Ultrasonic distance accuracy | Not yet run as a separate measurement | - | - |
| T7 | Detection and speed reduction | Stage 7, tissue box on the route line | Slows to 130 mm/s when the box is confirmed at 50 cm; yellow LED on with green | Pass, qualitative |
| T8 | Avoidance manoeuvre, no obstacle | Not applicable in stage 7 | The bypass only runs once an obstacle is confirmed | - |
| T9 | Avoidance with the tissue box | Stage 7, see the run log | Smooth S-curve past the box without contact, rejoins the route line | Pass from 11 Dec (final version) |
| T10 | Full route, repeatability | Stage 7, 3620 mm route | Stops on the 3620 mm mark. Measured lateral deviation still to be recorded in `tests/` | Pass, distance; deviation to measure |

## T1 - PI speed tracking with the wheels lifted

Target 120 mm/s. Representative telemetry:

```
TARGET,120.00,VL,122.17,VR,122.17,PWM_L,29,PWM_R,28,TICKS_L,6126,TICKS_R,6129
TARGET,120.00,VL,119.12,VR,119.12,PWM_L,29,PWM_R,29,TICKS_L,6204,TICKS_R,6208
TARGET,120.00,VL,117.94,VR,117.94,PWM_L,30,PWM_R,29,TICKS_L,6282,TICKS_R,6285
TARGET,120.00,VL,122.17,VR,119.12,PWM_L,29,PWM_R,29,TICKS_L,6361,TICKS_R,6364
```

**Observations**

- Both wheel speeds stayed within 2 % of the 120 mm/s target.
- The steady-state PWM of 28-30 is a useful measurement in its own right: it is the output needed
  to hold 120 mm/s, and it shows the fixed `BASE_PWM = 65` in the controller is more than twice
  what the motors actually require at this speed.
- Over the four samples the left wheel accumulated 235 counts and the right 235 counts.

**Limitation** - an unloaded wheel does not reproduce the friction and load of driving on a floor.

## T2 - PI speed tracking on the floor

Target 120 mm/s, USB cable attached. Representative telemetry, from the start of the run:

```
TARGET,120.00,VL,128.28,VR,109.96,PWM_L,28,PWM_R,38,TICKS_L,8608,TICKS_R,8476
TARGET,120.00,VL,183.26,VR,183.26,PWM_L,55,PWM_R,55,TICKS_L,8744,TICKS_R,8604
TARGET,120.00,VL,195.48,VR,192.42,PWM_L,42,PWM_R,43,TICKS_L,8887,TICKS_R,8744
TARGET,120.00,VL,177.15,VR,167.99,PWM_L,40,PWM_R,43,TICKS_L,9002,TICKS_R,8853
TARGET,120.00,VL,155.77,VR,149.66,PWM_L,36,PWM_R,40,TICKS_L,9217,TICKS_R,9059
TARGET,120.00,VL,137.44,VR,137.44,PWM_L,34,PWM_R,38,TICKS_L,9408,TICKS_R,9246
TARGET,120.00,VL,119.12,VR,119.12,PWM_L,31,PWM_R,32,TICKS_L,10241,TICKS_R,10086
TARGET,120.00,VL,119.12,VR,119.12,PWM_L,31,PWM_R,32,TICKS_L,11184,TICKS_R,11033
```

**Observations**

- The first samples are a start-up transient, not steady-state performance. Peak measured speed was
  195 mm/s against a 120 mm/s target, an overshoot of **63 %**.
- Cause: the controller applies a fixed feedforward of `BASE_PWM = 65` while T1 showed the motors
  need approximately 29 to hold the target. Adding `Kp * error` on top at start-up commands roughly
  three times the necessary output.
- After settling, both wheels held 119 mm/s with PWM 31 and 32.
- Between the last two samples the left wheel accumulated 943 counts and the right 947, a
  difference of 0.4 %.

**Conclusion** - the telemetry does **not** show a persistent wheel-speed imbalance large enough to
explain a consistent rightward drift. The physical cause was therefore investigated separately
rather than by changing the PI gains.

## T3 and T4 - straight-line travel, and the cable-drag finding

| Run | Cable | Observation |
|---|---|---|
| 1 | Attached, routed right | Drifted right |
| 2 | Attached, routed right | Drifted right |
| 3 | Attached, routed right | Drifted right |
| 4 | Removed from the robot | Travelled smoothly and straight for approximately 1 m |

**Conclusion** - the USB cable pulling sideways on the chassis was the cause of the drift, not a
control error. This is consistent with T2, where the measured wheel speeds were balanced. No change
was made to the PI gains or the motor direction flags.

**Action taken** - physical tests are now run with the cable detached from the robot. If serial
output is needed during a run, the cable must be supported so it exerts no force on the chassis.

**Still outstanding** - T4 is qualitative. A measured deviation over the full 3.62 m route,
repeated at least three times, is needed for the report. See T10.

## Stage 7 run log

Runs of the stage 7 program on the floor with the tissue box on the route line, filmed. Each row
is what was observed and the change made in response.

| Date and time | Observation | Change made |
|---|---|---|
| 10 Dec, evening | Bypass worked but passed tight to the box's far corner; run took about 38 s | Corner clearance measured (axle to side 80 mm, sensor 85 mm ahead, breadboard 40 mm rear overhang) and used in the path planner; cruise speed raised to 250 mm/s |
| 11 Dec, 17:03 | About 33 s; robot touched the box during the bypass and stopped short of the 362 cm mark. The odometer read 1082 mm before the start | `r` resets the journey distance as well; odometry over-reading identified as the cause of the contact |
| 11 Dec, 17:25 | Good run. Stopped about 33 cm before the 362 cm mark; slight wander after the bypass; braking into stops felt sharp | `COUNTS_PER_REV` 657 -> 720 (657 x 3620 / 3290 = 723); smooth brake ramps added |
| 11 Dec, 17:38 | Stopped on the mark, but the straight line was worse than in previous runs | Traced to wheel-size sensitivity of encoder heading; heading changed to gyro only, re-zeroed at every stop |
| 11 Dec, 17:51 | First run excellent. Runs after pressing reset swerved at the start | Reset was pressed with a hand on the robot during the gyro zero. Zero now measured on the floor just before the start, with a stillness check; MPU and I2C reset at start-up |
| 11 Dec, 18:08 | One of the best controlled runs: straight line held, smooth bypass, smooth stops, stopped on the mark | Final version. Route length and speed moved to a QUICK SETTINGS block |

To complete T10 for the report, record at least three runs in `tests/straight_line_test.csv` and
`tests/obstacle_avoidance_test.csv` (sideways offset at the end, contact yes/no, run time).

## Simulation of the final program

The unmodified stage 7 sketch was also run against a software model of the robot (wheel and motor
lag, encoder ticks, gyro with bias and noise, ultrasonic beam, robot outline including the
breadboard). These are simulation figures, not measurements.

| Case | Run time | Worst sideways error | Closest approach to box | Speed when motors cut at stops |
|---|---|---|---|---|
| Box at 1000 / 1500 / 2200 mm, matched wheels | 22.8-23.5 s | 9 mm | 57 mm | 41-62 mm/s |
| Same, wheels 0.5-1 % mismatched, noisy gyro | 23.0-23.5 s | 10-24 mm | 52 mm | 41-62 mm/s |
| Previous version (encoder heading), wheels 0.5 % mismatched | 23.1 s | 198 mm | -5 mm (contact) at 2200 mm | - |
| Route 3000 mm / 4500 mm at 250 mm/s | 21 s / 27 s | under 23 mm | 55 mm | under 70 mm/s |
| Cruise 150 / 200 / 280 mm/s | 29.3 / 25.3 / 22.3 s | under 23 mm | 55 mm | under 70 mm/s |

## Calibration

| Item | Status |
|---|---|
| C1 - distance scale | Done on the full route: with `COUNTS_PER_REV = 657` the robot stopped at 3290 mm of 3620 mm, giving 723; set to 720, which matches the theoretical value, and the robot now stops on the mark. At the finish the sketch prints the check `COUNTS_PER_REV = 720 x ROUTE_LENGTH_MM / real distance`. |
| C2 - turn scale | Replaced by a built-in check: after each bypass the sketch prints `# turning: gyro X deg, wheels Y deg, ratio R`. A ratio more than 5 % from 1.00 means `TRACK_WIDTH_MM` (148) needs scaling by that ratio. |
| C3 - feedforward | Replaced the fixed `BASE_PWM = 65` with a feedforward that scales with speed (`8 + 0.28 x target`) plus a per-motor offset learnt during steady driving. |
| Gyro zero | Automatic: measured on the floor before every start and re-learnt at every stop. The spread of the readings is printed; a still robot should read well under 150. |

## Issues found earlier, and how they were resolved

| Issue | Resolution |
|---|---|
| Stage 4 regressed the detection thresholds (20/25 cm) | Stage 7: slows at 50 cm, clears at 60 cm, bypass at 33 cm |
| Slowdown not observable in stage 4 | About 17 cm of visibly slower driving before the bypass starts |
| Start-up overshoot (63 % in T2) | Speed-scaled feedforward and the pull-away limit: 3-7 % |
| Safety stop during the manoeuvre | Ultrasonic readings are ignored while the robot is curving and the sensor is pointed at the side of the box; the safety stop stays active on straights and during the pass, and resumes automatically above 20 cm |
| No echo filtering | Median of the last three readings, and the obstacle must be confirmed before the speed reduction and bypass begin |
| LEDs not implemented | Implemented on A0-A2 since stage 4A |
| Robot swerved at the start after pressing reset | Gyro zero moved to just before the start, with a stillness check (see run log, 17:51) |
