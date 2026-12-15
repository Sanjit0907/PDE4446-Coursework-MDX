# PDE4446 Motion Control – Coursework 1

## Autonomous straight-line driving, timed stops and smooth obstacle avoidance on a TI-RSLK MAX robot

| Name | Student ID | Main responsibility |
|---|---|---|
| Sanjit Sriprasanna | M01142490 | Firmware, control loops, obstacle avoidance |
| Havinesh Kumar | M01152797 | Hardware integration, CAD and 3D printing, test data |

MSc Robotics · Middlesex University Dubai · December 2026

---

## Abstract

We built a two-wheel differential-drive robot that drives a 3620 mm route on its own. It stops
for 1 s after every 3 s of driving, three times. It detects a tissue box on its path and slows
down, drives round it on one smooth planned S-curve, and rejoins the original line at normal speed.
LEDs show each operating mode. The platform is a TI-RSLK MAX chassis with an Arduino Uno, wheel
encoders, an MPU-6050 gyro and an HC-SR04 ultrasonic sensor.

Each wheel's speed is controlled by a PI loop with a speed-scaled feedforward and a learnt
per-motor offset. Heading comes from the gyro alone, which is re-zeroed during every stop, because
encoder heading cannot detect a difference in wheel size. The bypass is planned once, when the
obstacle is confirmed, from the measured robot dimensions. It is then followed by a path tracker
combining curvature feedforward, Stanley cross-track correction and a gyro yaw-rate loop. The
robot brakes on time-based and distance-based ramps into every stop.

In the final floor runs the robot completed the route in about 23 s (down from 38 s), made all
three stops, passed the box without contact and stopped on the 3620 mm mark. Simulation of the
final firmware showed the robot stays within 2 cm of the line even with 1 % wheel-size mismatch.

---

## Contents

1. [Introduction and requirements](#1-introduction-and-requirements)
2. [Hardware platform](#2-hardware-platform)
3. [System architecture](#3-system-architecture)
4. [Operating modes and state machine](#4-operating-modes-and-state-machine)
5. [Control design](#5-control-design)
6. [Calibration](#6-calibration)
7. [Development process](#7-development-process)
8. [Testing and results](#8-testing-and-results)
9. [Discussion](#9-discussion)
10. [Limitations and future work](#10-limitations-and-future-work)
11. [Conclusion](#11-conclusion)
12. [How to run](#12-how-to-run)
13. [Repository structure](#13-repository-structure)
14. [References](#14-references)

---

## 1. Introduction and requirements

The task is to make a mobile robot follow a designated route autonomously, with timed stops and the
ability to deal with an obstacle placed randomly on its path. The robot must:

| # | Requirement (from the brief) | Our interpretation | How it is met | Section |
|---|---|---|---|---|
| R1 | Drive in a straight line along a designated route | Hold the start line for the whole route, at most 3620 mm | Wheel PI speed control + gyro line hold | [5.1](#51-wheel-speed-control), [5.3](#53-straight-line-hold) |
| R2 | Stop three times every three seconds | Time-based: drive 3 s, stop, three times | Drive timer in the state machine | [4](#4-operating-modes-and-state-machine) |
| R3 | Wait 1 s at each stop before resuming | A 1000 ms dwell with the wheels braked | STOPPED state, smooth braking into it | [5.6](#56-smooth-braking) |
| R4 | Detect a randomly placed obstacle, reduce speed, navigate around it | Non-contact detection, slow down, then a smooth bypass | Ultrasonic at 50 cm (slow) and 33 cm (plan the bypass) | [5.4](#54-obstacle-detection), [5.5](#55-planned-bypass) |
| R5 | Return to the original path and normal speed | Rejoin the same route line, not a parallel one | The planned path ends on the route line | [5.5](#55-planned-bypass) |
| R6 | LED indication of operating modes | Distinct LEDs for driving, stopping, avoidance | Green, red and yellow LEDs and combinations | [4](#4-operating-modes-and-state-machine) |

The obstacle is a tissue box measuring 100 × 100 × 120 mm, always placed on the route line. We
chose a smooth, continuous bypass rather than a stop-and-pivot manoeuvre, because the brief asks for
motion control. A continuous path that rejoins the original line is the harder and more
representative control problem.

---

## 2. Hardware platform

| Component | Part | Role | Key figure |
|---|---|---|---|
| Chassis | TI-RSLK MAX (round, two driven wheels + caster) | Mechanical base, battery holder, motor drivers | 70 mm wheels, 148 mm track |
| Controller | Arduino Uno (replacing the MSP432 LaunchPad) | Runs all sensing, control and logic | 16 MHz, 2 KB RAM, 10 Hz control loop |
| Motors + drivers | Gearmotors with DRV8838 drivers on the chassis board | Drive the wheels | 120:1 gearbox, PWM limited to 150 |
| Wheel encoders | Magnetic quadrature encoders | Wheel speed and odometry | 720 counts per wheel revolution, 0.305 mm per count |
| Heading sensor | MPU-6050 (GY-521), z-axis gyro, I²C on A4/A5 | Robot heading and yaw rate | ±500 °/s range, 65.5 counts per °/s |
| Obstacle sensor | HC-SR04 ultrasonic, TRIG D9, ECHO D7 | Distance to objects ahead | About ±15° beam, read every 100 ms |
| Indicators | Green (A0), red (A1), yellow (A2) LEDs, 220 Ω each | Operating mode | – |
| Power | 6 × AA; chassis 5 V into the Arduino 5 V pin | Supply | USB and the 5 V feed never connected together |
| Mounts | 3D-printed sensor mount and chassis extension layer | Hold the sensor, Arduino and breadboard | See [`cad/`](cad/) |

**Measured geometry** used by the path planner:

| Dimension | Value |
|---|---|
| Wheel axle centre to the robot's furthest point on the side | 80 mm |
| Wheel axle centre to the ultrasonic sensor's face | 85 mm |
| Breadboard overhang beyond the round body at the rear | 40 mm |

The full pin map is in [`hardware/pin_configuration.md`](hardware/pin_configuration.md) and the
component comparison in [`hardware/hardware_list.md`](hardware/hardware_list.md).

---

## 3. System architecture

The firmware runs a **sense → decide → act** cycle every 100 ms.

```mermaid
flowchart LR
    subgraph SENSE
        US[HC-SR04<br/>distance ahead]
        GY[MPU-6050<br/>yaw rate → heading]
        EN[Encoders x2<br/>wheel speed, odometry]
    end
    subgraph DECIDE["DECIDE · Arduino Uno"]
        SM[State machine<br/>which mode]
        PP[Path planner<br/>bypass curve]
        CT[Controllers<br/>line hold · path tracker · wheel PI]
    end
    subgraph ACT
        MD[DRV8838 → motors<br/>PWM + direction]
        LD[Mode LEDs]
        SR[Serial<br/>telemetry + tuning]
    end
    US --> SM
    GY --> CT
    EN --> CT
    EN --> SM
    SM --> PP --> CT
    CT --> MD
    SM --> LD
    CT --> SR
```

**Design decisions**

- **Non-blocking.** No `delay()` is used during a run. Every task is scheduled from `millis()`, so the
  control loop, sensor reads and serial interface are always serviced.
- **Interrupt-driven encoders.** The encoder A channels are on D2 and D3, the Uno's two external
  interrupt pins. At 250 mm/s each wheel produces about 820 counts/s, roughly 1640 interrupts per
  second in total, which uses 1–2 % of the processor.
- **Route frame.** Position is kept as *distance along the route* and *sideways offset from it*, both
  integrated from wheel distance and gyro heading. The planner, line hold and finish check all work
  in this frame.

---

## 4. Operating modes and state machine

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> DRIVING: 7 s auto-start, gyro zeroed on the floor
    DRIVING --> STOPPED: 3 s of driving (x3)
    STOPPED --> DRIVING: 1 s elapsed
    DRIVING --> AVOID: box confirmed at 33 cm, path planned
    AVOID --> DRIVING: back on the line, within 15 mm and 2.5°
    DRIVING --> FINISHED: 3620 mm reached
    FINISHED --> COMPLETE: on the mark
    DRIVING --> SAFETY: object closer than 15 cm
    SAFETY --> DRIVING: clear beyond 20 cm
```

The 3 s drive timer **pauses during the bypass and during a safety stop**, so a timed stop never
interrupts the avoidance curve.

| LEDs | Mode | Behaviour |
|---|---|---|
| Green blinking | Waiting | 7 s auto-start countdown |
| Green | Normal driving | Cruise at 250 mm/s with line hold |
| Green + yellow | Obstacle ahead | Box confirmed at 50 cm, speed reduced to 130 mm/s |
| Yellow | Avoiding | Following the planned curve at 140 mm/s |
| Red | Timed stop | 1 s dwell after each 3 s of driving |
| Red + yellow | Safety stop | Object closer than 15 cm; resumes beyond 20 cm |
| Green solid (at the end) | Complete | Route finished |
| Red blinking | Fault | Error state |

---

## 5. Control design

### 5.1 Wheel speed control

Each wheel has its own PI controller with feedforward, run every 100 ms:

$$
u = \underbrace{8 + 0.28\,v_{\text{target}}}_{\text{feedforward}} + \underbrace{o}_{\text{learnt offset}} + K_p\,e + \int K_i\,e\,dt,
\qquad e = v_{\text{target}} - v_{\text{measured}}
$$

with $K_p = 0.20$ and $K_i = 0.50$. The output $u$ is the PWM value, limited to 0–150.

- **Feedforward that scales with speed.** Early stages used a fixed base PWM of 65. Test T1 showed
  the motors only need about 29 PWM to hold 120 mm/s, so the fixed value suited one speed only. At
  every change of speed it caused a surge. In test T2 the robot overshot to 195 mm/s against a
  120 mm/s target, 63 % (Figure 3). The final feedforward scales with the target speed.
- **Learnt per-motor offset.** While the robot cruises steadily, each motor's extra PWM requirement
  is learnt slowly into $o$ (rate 0.05). The weaker motor's need is then supplied by the
  feedforward, not chased by the integrator.
- **Pull-away limit.** When starting from a stop, the target may lead the measured speed by at most
  100 mm/s, and the integrators are frozen while the limit is active.
- **Anti-windup.** The integral is clamped to ±60.

Together these reduced the start-up overshoot from 63 % to 3–7 %, measured in simulation of the
final firmware.

![Measured start-up overshoot, test T2](docs/figures/fig3_t2_startup_overshoot.svg)

PI was chosen over PID because wheel speed responds smoothly, and the feedforward already supplies
most of the output. A derivative term on the quantised 100 ms encoder speed would mostly add noise.

### 5.2 Heading estimation

Encoder heading is $\psi = (d_R - d_L)/T$, with track width $T = 148$ mm. It assumes both wheels
have exactly the same effective diameter. A 0.5 % difference, from wear, dust or uneven load, is
invisible to the encoders but turns the robot at:

$$
\omega = \frac{v \times 0.005}{T} = \frac{250 \times 0.005}{148} = 0.0084\ \text{rad/s} \approx 0.48^\circ/\text{s}
$$

In simulation this bent the route by 198 mm over 3.6 m. The final firmware therefore takes heading
from the **gyro alone** (encoders only if the gyro is not detected). The gyro's weaknesses are
handled directly:

| Gyro weakness | Handling |
|---|---|
| Bias (non-zero reading at rest) | Measured over 500 samples with the robot on the floor, 1.5 s before the auto-start |
| Robot moved during the zero | Readings that spread by more than 150 counts (2.3 °/s) are rejected; the robot waits 3 s and tries again |
| Bias drift during the run | Re-learnt during every 1 s stop, once the wheels have been still for 300 ms |
| Noise | 0.05 °/s deadband and the MPU-6050's 44 Hz digital low-pass filter |
| Left in a bad state by an Arduino reset | I²C bus recovery, a full MPU reset and a Wire timeout at every start-up |

With gyro heading, simulated drift stayed within 8–17 mm for wheel mismatches up to 2 %, and within
8 mm for gyro scale errors of ±3 %.

### 5.3 Straight-line hold

On straights the robot steers to remove both heading error and sideways offset $y$ from the route
line:

$$
\psi_{\text{ref}} = -\arctan\!\left(\frac{0.3\,y}{v + 20}\right),\ \ |\psi_{\text{ref}}| \le 4^\circ
\qquad
\omega_{\text{des}} = 1.5\,(\psi_{\text{ref}} - \psi)
$$

$$
\Delta v = \omega_{\text{des}}\,T + 0.25\,(\omega_{\text{des}} - \omega_{\text{gyro}})\,T,\quad |\Delta v| \le 40\ \text{mm/s}
$$

The two wheels are then commanded $v \mp \Delta v/2$. The lean towards the line is capped at 4°, so
corrections are gentle and the robot doesn't weave.

### 5.4 Obstacle detection

The HC-SR04 is read every 100 ms. The median of the last three readings is used, which rejects
single false echoes.

| Distance (sensor face to obstacle) | Response |
|---|---|
| > 50 cm | Normal speed, 250 mm/s |
| ≤ 50 cm, confirmed | Reduce to 130 mm/s (cleared again above 60 cm) |
| ≤ 33 cm | Plan the bypass and start it at 140 mm/s |
| ≤ 15 cm | Safety stop until the reading exceeds 20 cm |

The 17 cm between slowing down and starting the bypass makes the speed reduction clearly visible.
While the robot is curving, the sensor points at the side of the box, so its readings are ignored.
The safety stop stays active on straights and during the pass.

### 5.5 Planned bypass

The ultrasonic sensor gives distance but not bearing. The box is known to sit on the route line, so
its position is taken as on the line, within the ±15° beam. When the box is confirmed at 330 mm,
the whole bypass is planned at once. The axle is then 330 + 85 = 415 mm from the box's near face.

**Sideways offset.** The robot's centre must pass at

$$
\text{offset} = \underbrace{50}_{\text{half box}} + \underbrace{65}_{\text{clearance}} + \underbrace{80}_{\text{axle to side}} = 195\ \text{mm}
$$

**Path shape.** The path is a lane change out, a straight pass and a lane change back. Each lane
change uses the *smootherstep* polynomial [6]:

$$
y(s) = 195\,(6s^5 - 15s^4 + 10s^3), \qquad s = \frac{x}{L} \in [0,1]
$$

Its slope and curvature are both zero at each end, so the robot enters and leaves every curve with
no step in steering. The steepest point, at $s = 0.5$, has a slope of $1.875 \times 195 / L$, about
41° for the 420 mm out-curve.

- **Out-curve length** $L$: the longest between 420 and 240 mm that still clears the box's near corner.
- **Back-curve**: 300 mm long, starting as early as possible while keeping 65 mm between the box's
  far corner and the robot's outline, including the breadboard's 40 mm rear overhang.

![Planned bypass geometry](docs/figures/fig1_bypass_geometry.svg)

**Path tracker.** The difference in wheel speeds combines four terms:

1. **Curvature feedforward**, read 0.30 s ahead on the path to cover the wheels' response lag.
2. **Cross-track correction**, using the Stanley law [3] with gain 0.8 and 20 mm/s softening.
3. **Heading correction**, 4.0 per second.
4. **Gyro yaw-rate loop**, gain 0.25. Above 0.6 the wheels chatter.

The inner wheel is never commanded below 15 % of the speed, so the robot never pivots. The bypass
hands back to the straight drive once the robot is within 15 mm and 2.5° of the line. The line hold
removes what is left at full speed. If the robot started within 100 mm of the route line, it rejoins
the route line itself rather than a parallel one.

### 5.6 Smooth braking

The timed stops happen at a *time*, and the finish happens at a *place*, so they use different
limits on the speed command, with deceleration $a = 700$ mm/s²:

$$
\text{timed stops:}\quad v \le a\,(t_{\text{left}} - 0.2)
\qquad\qquad
\text{finish line:}\quad v \le \sqrt{50^2 + 2\,a\,d_{\text{left}}}
$$

The 0.2 s lead covers the wheels' response lag. Braking from 250 to 50 mm/s takes
$(250^2 - 50^2)/(2 \times 700) = 43$ mm and under 0.3 s. The motors are cut at about 50 mm/s
instead of 250 mm/s, for about 0.3 s added to the whole run. If the bypass ends with too little time
left to brake, the stop waits up to 0.4 s for the ramp rather than cutting at speed.

![Speed command into a timed stop](docs/figures/fig2_braking_profile.svg)

Figure 4 puts all of section 5 together: the speed profile of a full run, computed from the stage 7
control rules (a model of the rules, not a measurement).

![Speed profile of a full run](docs/figures/fig4_run_speed_profile.svg)

---

## 6. Calibration

| Item | Method | Result |
|---|---|---|
| Counts per wheel revolution | Theory: 12 counts per motor revolution × 120:1 gearbox, both edges of one channel → 720. Test: with 657 the robot stopped at 3290 mm on a 3620 mm route, so 657 × 3620 / 3290 = 723 | **720**; the robot now stops on the mark |
| Distance per count | $\pi \times 70 / 720$ | 0.3054 mm |
| Track width | Built-in check after each bypass: `# turning: gyro X°, wheels Y°, ratio R`. A ratio more than 5 % from 1.00 suggests a new value | 148 mm |
| Gyro zero | Automatic before every start and at every stop | – |
| Bypass clearances | Live serial keys (`u`/`i`, `n`/`m`, `j`/`k`), then copied into the code | 65 mm side, 65 mm far corner, 300 mm return |

---

## 7. Development process

The robot was developed in stages, each kept as a runnable sketch so that progress is traceable
and any stage can be re-tested.

| Stage | Sketch | What it added | Why it was replaced |
|---|---|---|---|
| 0 | `stage0_teleop_test` | Keyboard control of each motor, encoder reading | Bring-up only |
| 1 | `stage1_straight_line_pid` | Closed-loop PI speed control per wheel | No sequence |
| 2 | `stage2_three_second_stops` | Drive 3 s / stop 1 s, three times | No obstacle handling |
| 3A, 3C | `stage3a_ultrasonic_test`, `stage3c_obstacle_safety_stop` | Distance measurement, slow-down, safety stop | Could not avoid |
| 4, 4A | `stage4_right_side_avoidance`, `stage4a_right_side_avoidance_led` | Encoder-measured rectangle with pivot turns; LEDs, auto-start, encoder direction fix | Stopped and pivoted: not smooth |
| 5 | `stage5_scurve_avoidance` | Continuous S-curve bypass from odometry | Drifted with wheel slip in the curve |
| 6A, 6 | `stage6a_imu_test`, `stage6_imu_scurve` | MPU-6050 bring-up and gyro-assisted curve | Superseded by the route-frame rework |
| 7A | `stage7a_encoder_route` | Route frame (along-track distance, sideways offset); sign fixes in PI and pivot logic | Bypass still built from separate steps |
| 7B | `stage7b_option_b_arc_bypass` | Four chained arc phases with gyro heading | Speed surges and overshoot at each phase change |
| **7** | **`stage7_path_bypass`** | **Planned path, path tracker, gyro heading, smooth braking, quick settings** | **Final** |

A detailed log of every step is in [`docs/development_timeline.md`](docs/development_timeline.md).

---

## 8. Testing and results

### 8.1 Bench and early floor tests

| # | Test | Result | Verdict |
|---|---|---|---|
| T0 | Motor direction and encoder counting | Left encoder counted backwards; corrected | Pass |
| T1 | PI speed tracking, wheels lifted, 120 mm/s | Both wheels 118–122 mm/s, PWM 28–30 | Pass |
| T2 | PI speed tracking on the floor, 120 mm/s | Start-up peak 195 mm/s (63 %), settled to 119 mm/s; wheel counts within 0.4 % | Pass at steady state |
| T3 | Straight line, USB cable attached | Drifted right on all 3 runs | Fail |
| T4 | Straight line, cable removed | Straight over about 1 m | Pass |

T3 and T4 showed that the drift was caused by the cable pulling sideways on the chassis, not by the
controller. T2 had already shown the wheel speeds were balanced. All later runs were untethered.

### 8.2 Floor runs of the final program

Each run was filmed. Each run exposed one problem, which was fixed before the next.

| Run (Dec 2026) | Observation | Cause | Change |
|---|---|---|---|
| 10 Dec | Run took about 38 s; passed tight to the box's far corner | Path sized without the real robot dimensions | Measured 80 / 85 / 40 mm into the planner; cruise speed 250 mm/s |
| 11 Dec, 17:03 | Touched the box; stopped short of the 362 cm mark | Odometry over-reading distance | Journey reset added; calibration investigated |
| 11 Dec, 17:25 | Good run, but stopped 33 cm short; braking felt sharp | `COUNTS_PER_REV` 657 too low | Set to 720; brake ramps added |
| 11 Dec, 17:38 | On the mark, but the straight line was worse | Encoder heading blind to wheel-size difference | Heading from the gyro, re-zeroed at stops |
| 11 Dec, 17:51 | First run excellent; swerved at the start after pressing reset | Gyro zeroed while the robot was being handled | Zero taken on the floor before the start, with a stillness check; MPU and I²C reset |
| 11 Dec, 18:08 | Straight line held, smooth bypass, smooth stops, stopped on the mark | – | **Final version** |

### 8.3 Simulation of the final firmware

The unmodified stage 7 firmware was compiled against a software model of the robot. The model
includes motors with a first-order lag, encoder ticks, a gyro with bias and noise, a ray-cast
ultrasonic beam and the robot's outline including the breadboard. It allowed cases that are hard to
set up on the floor, such as a deliberately mismatched wheel. These are simulation results, not
measurements.

| Case | Run time | Worst sideways error | Closest approach to box | Speed when motors cut at stops |
|---|---|---|---|---|
| Box at 1000 / 1500 / 2200 mm, matched wheels | 22.8–23.5 s | 9 mm | 57 mm | 41–62 mm/s |
| Same, wheels 0.5–1 % mismatched, noisy gyro | 23.0–23.5 s | 10–24 mm | 52 mm | 41–62 mm/s |
| Previous version (encoder heading), 0.5 % mismatch | 23.1 s | 198 mm | contact at 2200 mm | – |
| Route 3000 / 4500 mm at 250 mm/s | 21 / 27 s | < 23 mm | 55 mm | < 70 mm/s |
| Cruise 150 / 200 / 280 mm/s | 29.3 / 25.3 / 22.3 s | < 23 mm | 55 mm | < 70 mm/s |

### 8.4 Results against the requirements

| # | Requirement | Result | Evidence |
|---|---|---|---|
| R1 | Straight line along the route | Held the line through all three stops and the bypass; stopped on the 3620 mm mark | Floor runs; simulation < 2 cm with 1 % wheel mismatch |
| R2 | Three stops every 3 s | 3 of 3 | Floor runs |
| R3 | 1 s at each stop | 1000 ms dwell, braked smoothly from about 50 mm/s | Floor runs; Figure 2 |
| R4 | Detect, slow, avoid | Slowed at 50 cm, smooth S-curve from 33 cm, no contact | Floor runs; Figure 1 |
| R5 | Return to the original path and speed | Rejoined the route line, back to 250 mm/s | Floor runs |
| R6 | LED mode indication | Green / red / yellow and combinations | Floor runs |
| – | Run time | About 38 s → about 23 s | Floor runs; Figure 4 |

The full test record is in [`docs/testing_and_results.md`](docs/testing_and_results.md).

---

## 9. Discussion

**Planning the whole path at once was the key design change.** Stages 4 to 7B built the bypass from
separate steps: turn, drive, turn back, realign. Every hand-over between steps was a discontinuity
in the speed or steering command, so the robot surged or overshot, and the end position depended on
how each step went. Planning one continuous curve, with zero curvature at both ends, removed those
hand-overs. It also made the clearance a designed number (65 mm) instead of an outcome.

**The right sensor for each quantity.** Encoders are excellent for distance and speed, and poor for
heading over a long run, because they cannot see a difference in wheel size. The gyro is the
reverse: excellent for rotation, but it needs its bias managed. Giving each sensor the job it does
well was more robust than blending them. A 2 s complementary blend was tried, and still let the
encoders dominate slow drift.

**Measure, then design.** Two of the biggest improvements came from measurement rather than tuning:

- the robot's real dimensions, which fixed the tight corner;
- the full-route distance check, which fixed the 33 cm shortfall and confirmed the theoretical
  720 counts per revolution.

**Testing found the non-obvious failures.** The cable drag (T3/T4) and the gyro zeroed during
handling (run 17:51) were not control problems at all. Neither would have been found by tuning gains.

**Trade-offs.**

- Braking ramps cost about 0.3 s per run in exchange for smooth stops.
- The 33 cm trigger distance trades a slightly longer slow section for a gentler 420 mm out-curve.
- Gyro-only heading needs about a second of stillness before the start, which the firmware enforces.

---

## 10. Limitations and future work

| Limitation | Effect | Proposed improvement |
|---|---|---|
| Single fixed forward-facing ultrasonic sensor | Gives distance, not bearing: the box is assumed on the line and the bypass side is fixed | Add a side-facing ultrasonic sensor to measure the pass directly |
| Bypass sized for a known obstacle | The path assumes a 100 × 100 mm footprint | A short scan to estimate width and choose the freer side |
| Gyro needs a still start | About 1 s untouched before the start | Estimate gyro bias online while driving |
| Line deviation judged by eye on the floor | A logging cable drags the robot (T3) | Bluetooth or SD-card logging of every run |
| No contact sensing | The safety stop depends on the ultrasonic sensor alone | Use the kit's bumper switches as a last-resort stop |

---

## 11. Conclusion

The robot meets all six requirements in one continuous run. It holds a 3620 mm line, makes three
timed 1 s stops with smooth braking, detects the obstacle and slows down, and passes it without
contact on a single planned S-curve. It then rejoins the original line at normal speed and stops on
the finish mark, with LEDs indicating each mode.

Three techniques made this possible:

- a speed-scaled feedforward PI loop per wheel;
- gyro-only heading with bias management;
- a bypass planned once from measured dimensions and followed by a curvature-feedforward tracker.

The development, eight stages and a filmed test log, shows that the largest gains came from
measuring the system and from finding non-control failures through testing, as much as from the
control laws themselves.

---

## 12. How to run

1. Open `src/stage7_path_bypass/stage7_path_bypass.ino` in the Arduino IDE, select **Arduino Uno**
   and the port, and upload with the chassis 5 V feed disconnected.
2. Unplug USB and connect the chassis 5 V feed to the Arduino's 5 V pin.
3. Place the robot on the start mark, press reset and **take your hands off**. The gyro zero is
   measured 1.5 s before the 7 s auto-start. If the robot was moved, it waits 3 s and tries again.
4. Optional Serial Monitor: 115200 baud, **No line ending**.

**Quick settings**, at the top of the sketch:

```cpp
#define ROUTE_LENGTH_MM     3620   // start mark to stop line (mm)
#define CRUISE_SPEED_MMPS   250    // normal speed (mm/s), 150-280
```

**Serial commands**

| Key | Action |
|---|---|
| `w` | Start now |
| `x` / space | Stop and cancel |
| `+` / `-` | Cruise speed ±10 mm/s (40–280), until reset |
| `r` | Reset encoders and journey (1 m push test) |
| `g` | Re-measure the gyro zero (idle, still) |
| `u` / `i` | Side gap to the box −/+ 5 mm |
| `n` / `m` | Far-corner gap −/+ 5 mm |
| `j` / `k` | Return curve −/+ 20 mm |
| `v` | Show bypass values |
| `p` | Telemetry on/off |

---

## 13. Repository structure

| Path | Contents |
|---|---|
| [`src/`](src/) | One folder per sketch (stages 0 to 7); `stage7_path_bypass` is the final program |
| [`hardware/`](hardware/) | Pin map and component list with selection reasoning |
| [`cad/`](cad/) | 3D-printed sensor mount and chassis extension, with measured robot dimensions |
| [`docs/system_design.md`](docs/system_design.md) | Full design justification and calculations |
| [`docs/testing_and_results.md`](docs/testing_and_results.md) | Complete test record, telemetry and calibration |
| [`docs/development_timeline.md`](docs/development_timeline.md) | Step-by-step development log |
| [`docs/figures/`](docs/figures/) | Figures used in this report |
| [`docs/presentation/`](docs/presentation/) | Project presentation: PowerPoint with animated slides, and a PDF copy for viewing in the browser |

---

## 14. References

1. Texas Instruments, *TI-RSLK MAX Robotics System Learning Kit – User Guide* (SEKP166), 2019.
2. Texas Instruments, *TI-RSLK MAX Construction Guide* (SEKP164), 2019.
3. G. M. Hoffmann, C. J. Tomlin, M. Montemerlo and S. Thrun, "Autonomous automobile trajectory
   tracking for off-road driving: controller design, experimental validation and racing,"
   *Proc. American Control Conference*, 2007.
4. K. J. Åström and R. M. Murray, *Feedback Systems: An Introduction for Scientists and Engineers*,
   Princeton University Press, 2008.
5. R. Siegwart, I. R. Nourbakhsh and D. Scaramuzza, *Introduction to Autonomous Mobile Robots*,
   2nd ed., MIT Press, 2011.
6. K. Perlin, "Improving noise," *ACM Transactions on Graphics (SIGGRAPH)*, vol. 21, no. 3, 2002.
7. InvenSense, *MPU-6000 and MPU-6050 Product Specification*, Rev. 3.4, 2013.
8. Arduino, *Arduino Uno Rev3 documentation* and *Language Reference*, docs.arduino.cc.
