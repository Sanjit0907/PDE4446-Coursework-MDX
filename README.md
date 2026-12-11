# PDE4446 Motion Control - Coursework 1

Autonomous motion control for a two-wheel differential-drive mobile robot, built on the
**TI-RSLK MAX** chassis with an **Arduino Uno** replacing the MSP432 LaunchPad.

## Team

| Name | Student ID | Main responsibility |
|---|---|---|
| Sanjit Sriprasanna | M01142490 | Firmware, control loops, obstacle avoidance |
| Havinesh Kumar | M01152797 | Hardware integration, CAD and 3D printing, test data |

Middlesex University Dubai - MSc Robotics

## What the robot does

1. Drives in a straight line along a designated route (3.62 m by default) using encoder-based
   PI speed control on each wheel, with the MPU-6050 gyro holding the heading and pulling out any
   sideways drift.
2. Stops three times, each stop after three seconds of driving, holding each stop for one second.
   It brakes smoothly into every stop and into the finish line.
3. Detects a randomly placed obstacle (a 10 x 10 x 12 cm tissue box on the route line) with a
   forward-facing HC-SR04 ultrasonic sensor and reduces speed.
4. Drives round it on one smooth, planned S-curve: the path is sized when the obstacle is
   confirmed, then tracked using the gyro heading and wheel odometry. No pivots, no stopping.
5. Rejoins the original line and returns to normal travelling speed.
6. Indicates the current operating mode on LEDs.

## Repository layout

| Path | Contents |
|---|---|
| `src/` | Arduino sketches, one folder per sketch (required by the Arduino IDE) |
| `hardware/` | Pin map, wiring diagram, component list |
| `cad/` | 3D printed parts: chassis extension layer and ultrasonic sensor mount |
| `docs/` | Development timeline, system design and justification, test results |
| `tests/` | Raw measurement data in CSV form |

## Sketches

Each sketch is a development stage, kept so the progression is visible and so any stage can be
re-run on its own for testing. Folder names match the `.ino` filenames, as the Arduino IDE requires.

| Stage | Sketch | Purpose |
|---|---|---|
| 0 | `src/stage0_teleop_test/` | Bring-up: drive each motor and read each encoder from keyboard commands. Open loop |
| 1 | `src/stage1_straight_line_pid/` | Encoder-based closed-loop PI speed control on each wheel, straight-line driving |
| 2 | `src/stage2_three_second_stops/` | Adds the timed sequence: drive 3 s, stop 1 s, three times |
| 3A | `src/stage3a_ultrasonic_test/` | HC-SR04 distance measurement on its own, no motor control |
| 3C | `src/stage3c_obstacle_safety_stop/` | Adds obstacle detection, speed reduction to 60 mm/s at 40 cm, and a safety stop at 15 cm |
| 4 | `src/stage4_right_side_avoidance/` | Adds the predetermined right-side bypass manoeuvre (pivot turns) |
| 4A | `src/stage4a_right_side_avoidance_led/` | Encoder direction fix, mode LEDs, 7 s auto-start, adjustable turn angle |
| 5 | `src/stage5_scurve_avoidance/` | Replaces the pivots with an odometry-based S-curve bypass |
| 6A | `src/stage6a_imu_test/` | MPU-6050 bring-up: orientation and sign test of the gyro |
| 6 | `src/stage6_imu_scurve/` | Gyro-assisted odometry: S-curve bypass and line holding with the IMU |
| 7A | `src/stage7a_encoder_route/` | Route-frame rework: encoder heading on straights, gyro during the bypass, fixes to the signed PI and pivot sign |
| 7B | `src/stage7b_option_b_arc_bypass/` | Arc bypass as four chained phases (curve out, hold, curve back, realign) |
| 7 | `src/stage7_path_bypass/` | **Current main program.** Planned-path bypass with gyro heading, smooth braking and quick settings |

The motor and encoder bring-up tests are both covered by stage 0; there is no separate
`motor_test` or `encoder_test`. Stage 7 is the working program.

## How to run (stage 7)

1. Open `src/stage7_path_bypass/stage7_path_bypass.ino` in the Arduino IDE, select
   **Arduino Uno** and the correct COM port, and upload.
2. Power the Arduino from the chassis 5 V (not USB and the 5 V jumper at the same time).
3. Press reset, place the robot on the start mark, and **take your hands off**. About 1.5 s
   before the 7 s auto-start the gyro zero is measured with the robot sitting still. If it was
   moved, Serial Monitor shows `# ROBOT MOVED DURING GYRO ZERO` and it waits 3 s and tries again.
4. Serial Monitor (optional): **115200 baud**, line ending **No line ending**.

### Quick settings

The two values most likely to change are at the very top of the sketch:

```cpp
#define ROUTE_LENGTH_MM     3620   // total distance, start mark to stop line (mm)
#define CRUISE_SPEED_MMPS   250    // normal straight-line speed (mm/s), 150-280
```

Nothing else needs editing. The stops are timed (3 s drive / 1 s stop), so a different speed
moves where along the route they fall.

### Serial commands

| Key | Action |
|---|---|
| `w` | Start the sequence now |
| `x` or space | Stop and cancel |
| `+` / `-` | Normal speed up / down by 10 mm/s (40-280), until the next reset |
| `r` | Reset the encoder counts and journey distance |
| `g` | Re-measure the gyro zero (robot idle and still) |
| `j` / `k` | Bypass return arc 20 mm shorter / longer |
| `n` / `m` | Gap to the obstacle's far corner 5 mm smaller / larger |
| `u` / `i` | Side gap to the obstacle 5 mm smaller / larger |
| `v` | Show the current bypass values |
| `p` | Toggle telemetry |

### Mode LEDs

| LED (pin) | Meaning |
|---|---|
| Green (A0) | Driving normally; blinking = waiting for the auto-start; solid at the end = complete |
| Green + yellow | Obstacle detected, reduced speed |
| Yellow (A2) | Avoiding the obstacle |
| Red (A1) | Timed stop |
| Red + yellow | Safety stop (obstacle closer than 15 cm) |
| Red blinking | Fault |

## Current status

| Item | Status |
|---|---|
| Motors and encoders | Working, `COUNTS_PER_REV = 720` checked against a 3.62 m tape run |
| Straight-line control | Working: wheel PI with gyro line hold |
| Three timed stops with smooth braking | Working |
| Obstacle detection and speed reduction | Working (slows at 50 cm, bypass starts at 33 cm) |
| Smooth S-curve bypass and return to the line | Working |
| Mode LEDs | Working |
| Stops on the 3.62 m mark | Working |

## Limitations

1. **The ultrasonic sensor is fixed and forward-facing.** It measures distance, not bearing, so
   the obstacle is assumed to be on the route line and the bypass side is fixed.
2. **The bypass is sized for the known obstacle** (100 x 100 mm footprint). A much wider object
   would need `OBSTACLE_WIDTH_MM` changed.
3. **Gyro zero needs the robot still** for about a second before the start; the sketch checks
   this and waits if it was moved.
4. **USB cable drag affects straight-line tests.** See `docs/testing_and_results.md`, test T3.
