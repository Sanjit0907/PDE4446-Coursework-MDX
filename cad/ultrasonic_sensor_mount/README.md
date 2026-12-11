# Ultrasonic sensor mount

3D printed bracket holding the HC-SR04 at the front of the robot, facing straight ahead at a fixed
height.

Commit both the editable source file and the exported `.stl`.

| File | Description |
|---|---|
| | |

Measured once fitted - these two numbers are used by the avoidance calculations and must be
recorded here:

| Measurement | Value |
|---|---|
| Sensor face height above the floor | mm (to be measured) |
| Sensor face to the wheel axle | 85 mm (`SENSOR_AHEAD_MM`) |
| Wheel axle to the robot's furthest point on the side | 80 mm (`ROBOT_RADIUS_MM`) |
| Breadboard overhang beyond the round body at the rear | 40 mm (`REAR_OVERHANG_MM`) |

These are the values used by the bypass path planner in `src/stage7_path_bypass`.
