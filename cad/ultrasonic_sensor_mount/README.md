# Ultrasonic sensor mount

3D printed bracket holding the HC-SR04 at the front of the robot, facing straight ahead at a fixed
height.

Measured with the mount fitted:

| Measurement | Value |
|---|---|
| Sensor face to the wheel axle | 85 mm (`SENSOR_AHEAD_MM`) |
| Wheel axle to the robot's furthest point on the side | 80 mm (`ROBOT_RADIUS_MM`) |
| Breadboard overhang beyond the round body at the rear | 40 mm (`REAR_OVERHANG_MM`) |

These are the values used by the bypass path planner in `src/stage7_path_bypass`.
