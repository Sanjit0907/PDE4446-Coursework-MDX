# Parameter reference

Every value in the stage 7 sketch that affects how the robot behaves: its setting, what it does, and
what happens if it is changed. Values are from `src/stage7_path_bypass/stage7_path_bypass.ino`.

## Quick settings

| Parameter | Value | What it does |
|---|---|---|
| `ROUTE_LENGTH_MM` | 3620 | Distance from the start mark to the stop line |
| `CRUISE_SPEED_MMPS` | 250 | Normal straight-line speed; 150 to 280 tested |

## Robot geometry (measured)

| Parameter | Value | What it does |
|---|---|---|
| `WHEEL_DIAMETER_MM` | 70 | Converts wheel turns into distance |
| `COUNTS_PER_REV` | 720 | Encoder counts per wheel revolution (0.305 mm per count) |
| `TRACK_WIDTH_MM` | 148 | Distance between the wheels; converts wheel speed difference into turning |
| `ROBOT_RADIUS_MM` | 80 | Axle centre to the robot's furthest side point |
| `SENSOR_AHEAD_MM` | 85 | Axle centre to the ultrasonic sensor's face |
| `REAR_OVERHANG_MM` | 40 | How far the breadboard sticks out at the back |
| `BREADBOARD_HALF_WIDTH_MM` | 40 | Half the breadboard's width, for the far-corner check |

## Wheel speed control

| Parameter | Value | What it does | If raised |
|---|---|---|---|
| `KP` | 0.20 | Proportional gain: reacts to the current speed error | Faster response, but oscillation |
| `KI` | 0.50 | Integral gain: removes lasting errors | Removes drag faster, but overshoot |
| `FF_OFFSET` | 8 | Feedforward: base PWM | – |
| `FF_SLOPE` | 0.28 | Feedforward: extra PWM per mm/s of target speed | – |
| `INTEGRAL_LIMIT` | 60 | Cap on the integral (anti-windup) | Bigger surges after limits |
| `PWM_MAX` | 150 | Highest PWM sent to a motor | Faster, but harder on the motors |
| `PULLAWAY_LEAD_MMPS` | 100 | How far the target may lead the real speed when pulling away | More overshoot at start |
| `CONTROL_INTERVAL_MS` | 100 | Control loop period (10 Hz) | – |

## Straight-line hold

| Parameter | Value | What it does |
|---|---|---|
| `HOLD_K_HEADING` | 1.5 /s | How strongly the robot turns to correct its heading |
| `HOLD_K_CROSSTRACK` | 0.3 | How strongly sideways drift is pulled back to the line |
| `HOLD_MAX_LEAN_DEG` | 4 | Largest angle it will aim back towards the line |
| `HOLD_MAX_DV` | 40 mm/s | Largest speed difference between the wheels for corrections |

## Gyro

| Parameter | Value | What it does |
|---|---|---|
| `GYRO_SCALE` | 65.5 counts per deg/s | MPU-6050 at +/-500 deg/s range |
| `GYRO_DEADBAND_DPS` | 0.05 | Readings smaller than this are treated as zero |
| `GYRO_CAL_SAMPLES` | 500 | Samples averaged for the gyro zero (about 1 s) |
| `GYRO_STILL_SPREAD` | 150 counts | Above this spread, the robot was moving during the zero |
| `GYRO_BIAS_TRACK_RATE` | 0.01 | How fast the zero is re-learnt during stops |
| `HEADING_FUSION_TC_S` | 0 | 0 = heading from the gyro alone |

## Obstacle detection

| Parameter | Value | What it does |
|---|---|---|
| `OBSTACLE_DETECT_CM` | 50 | Box confirmed: slow down |
| `OBSTACLE_CLEAR_CM` | 60 | Box gone: back to normal speed |
| `AVOIDANCE_TRIGGER_CM` | 33 | Plan and start the bypass |
| `SAFETY_STOP_CM` | 15 | Emergency stop distance |
| `SAFETY_RESUME_CM` | 20 | Resume after a safety stop |
| `OBSTACLE_SPEED` | 130 mm/s | Speed after the box is detected |
| `SENSOR_INTERVAL_MS` | 100 | How often the ultrasonic sensor is read |

## Bypass path

| Parameter | Value | What it does |
|---|---|---|
| `OBSTACLE_WIDTH_MM` / `OBSTACLE_DEPTH_MM` | 100 / 100 | Size of the box |
| `CLEARANCE_MM` | 65 | Side gap between robot and box (keys `u`/`i`) |
| `CLEARANCE_BACK_MM` | 65 | Gap to the far corner on the way back (keys `n`/`m`) |
| `OUT_CURVE_MAX_MM` / `OUT_CURVE_MIN_MM` | 420 / 240 | Range for the curve out |
| `BACK_CURVE_MM` | 300 | Length of the curve back (keys `j`/`k`) |
| `AVOIDANCE_SPEED` | 140 mm/s | Speed through the bypass |
| `BEAM_HALF_ANGLE_DEG` | 15 | Width of the ultrasonic beam, used to place the box |
| `RETURN_TO_ROUTE_MAX_MM` | 100 | Rejoin the route line if within this distance of it |
| `FINISH_LATERAL_MM` / `FINISH_HEADING_DEG` | 15 / 2.5 | How close to the line before handing back to straight driving |

## Path tracker

| Parameter | Value | What it does |
|---|---|---|
| `K_CROSSTRACK` | 0.8 | Stanley gain: steers back towards the path |
| `CROSSTRACK_SOFT` | 20 mm/s | Keeps the steering calm at low speed |
| `K_HEADING` | 4.0 /s | Turns to match the path's direction |
| `K_YAW_RATE` | 0.25 | Gyro yaw-rate correction; above 0.6 the wheels chatter |
| `CURVATURE_PREVIEW_S` | 0.30 s | How far ahead it reads the curve, to cover wheel lag |
| `INNER_WHEEL_MIN_FRAC` | 0.15 | Inner wheel never below 15% speed, so no pivoting |

## Timing and braking

| Parameter | Value | What it does |
|---|---|---|
| `DRIVE_DURATION_MS` | 3000 | Driving time before each stop |
| `STOP_DURATION_MS` | 1000 | Length of each stop |
| `TOTAL_STOPS` | 3 | Number of timed stops |
| `BRAKE_DECEL_MMPS2` | 700 | Braking deceleration |
| `BRAKE_LEAD_S` | 0.20 s | Margin for wheel response when braking into a timed stop |
| `AUTOSTART_MS` | 7000 | Wait after reset before starting |
| `GYRO_ZERO_BEFORE_START_MS` | 1500 | When the gyro zero is measured, before the start |
