# Troubleshooting

Common problems with the stage 7 robot, what causes them, and how to fix them.

## Driving

| Symptom | Likely cause | Fix |
|---|---|---|
| Robot doesn't move after 7 s | Auto-start cancelled, or motors not powered | Press reset; check the chassis power switch and batteries |
| One wheel spins backwards | Motor or encoder direction setting wrong | Check `LEFT/RIGHT_MOTOR_INVERTED` and `LEFT/RIGHT_ENC_INVERTED`; test with stage 0 |
| Swerves right at the start | Gyro zeroed while the robot was being handled | Press reset and take your hands off; watch for `# GYRO ZEROED ON THE FLOOR` |
| Slowly drifts off the line | Gyro not detected (encoder fallback), or a loose gyro | Check the start-up message says `MPU-6050 DETECTED`; tighten the gyro mount |
| Pulled to one side on the bench | USB cable dragging | Run without the cable |
| Speed surges after each stop | Old sketch with fixed base PWM | Use stage 7, which has the pull-away limit |
| Can't reach 250 mm/s | Weak batteries | Fresh batteries, or lower `CRUISE_SPEED_MMPS` |

## Distance and stops

| Symptom | Likely cause | Fix |
|---|---|---|
| Stops short of or past the mark | `COUNTS_PER_REV` wrong | Full-route test in `calibration_guide.md` |
| Stops come at odd places | Normal: the stops are timed (3 s driving), not placed, and the timer pauses during the bypass | No fix needed |
| Stops feel sudden | Very old sketch without brake ramps | Use stage 7 |

## Obstacle and bypass

| Symptom | Likely cause | Fix |
|---|---|---|
| Starts a bypass with no box there | Sensor tilted down and seeing the floor | Level the sensor mount |
| Doesn't see the box | Sensor wiring (TRIG D9, ECHO D7), or box off the line | Check wiring; the box must be on the route line |
| Passes too close to the box | Side gap too small for this robot | Press `i` to add 5 mm at a time, or raise `CLEARANCE_MM` |
| Rear of the robot clips the box's far corner | Return curve starts too early | Press `m` to add corner gap, or `k` for a longer return curve |
| Doesn't come back fully onto the line | Track width slightly off | Check the `# turning: … ratio` line after the bypass |
| Robot stops in front of the box (red + yellow) | Safety stop: box closer than 15 cm | It resumes once the path is clear beyond 20 cm |

## Sensors and start-up

| Symptom | Likely cause | Fix |
|---|---|---|
| `MPU-6050 NOT DETECTED - ENCODER FALLBACK` | Gyro wiring | SDA to A4, SCL to A5, VCC to 5 V, GND to GND |
| `ROBOT MOVED DURING GYRO ZERO` keeps repeating | Robot is being touched, or the table is vibrating | Hands off, put it on the floor |
| Red LED blinking | Fault state | Read the last messages in the Serial Monitor |
| Upload fails | Wrong port, or the 5 V feed connected with USB | Disconnect the chassis 5 V and pick the right port |
