Project Development Timeline

Phase 1 – Mechanical Assembly and Hardware Setup
1. Chassis Assembly: Assembled the TI-RSLK MAX chassis, attached both drive wheels, and installed the castor wheel to complete the mechanical assembly.

2. Encoder Wiring and Pin Configuration: Identified the encoder signal connections and determined the required pin configuration. Soldered the necessary header pins to establish reliable electrical connections.

3. Arduino and Motor Driver Integration: Connected the Arduino Uno to the motor driver, DC motors, and wheel encoders, establishing the hardware interface for robot control and feedback.

Phase 2 – Motor and Encoder Characterization

4. Encoder Reading Verification: Developed and tested the encoder-reading functionality to obtain tick counts from both wheels. Verified encoder responses and configured the tick-to-distance conversion based on the wheel dimensions and encoder resolution.

5. Motor Direction and Speed Testing: Tested individual motor operation to verify rotational direction and functionality. Evaluated motor speed behavior and established suitable operating parameters.

6. Straight-Line Motion Control: Implemented encoder-based closed-loop speed control using a PI/PID-based approach. Gradually tuned the controller through repeated testing and parameter adjustments to minimize differences between the left and right wheel speeds and improve straight-line motion.


Phase 3 – Motion Sequence Implementation
7. Timed Stop-and-Go Sequence: Implemented the required motion sequence in which the robot drives for 3 seconds, stops for 1 second, and repeats this sequence for three stops before continuing forward.

8. Speed Variation and Operating Modes: Introduced different speed settings to accommodate the robot's operating requirements, including normal forward motion and reduced-speed operation during obstacle-related tasks.


Phase 4 – Obstacle Detection
9. Ultrasonic Sensor Integration: Connected the HC-SR04 ultrasonic sensor to the Arduino Uno and developed the distance-measurement functionality. Verified sensor readings through practical testing.

10. Obstacle Detection Threshold Configuration: Established and tested the obstacle trigger distance using ultrasonic measurements. Configured suitable detection, safety-stop, and resume thresholds to control the robot's response to nearby obstacles.


Phase 5 – Obstacle Avoidance Development
11. Research and Evaluation of Obstacle Avoidance Methods: Researched existing obstacle avoidance approaches and evaluated their suitability for the robot's differential-drive configuration, available sensors, and project requirements.

12. Selection of Obstacle Avoidance Strategy: Selected a Predefined Encoder-Based Right-Side Obstacle Avoidance Manoeuvre. Developed a predetermined sequence of turns and linear movements to navigate around an obstacle and return to the original path.

13. Integration with Straight-Line Motion Control: Integrated the obstacle avoidance sequence with the existing encoder-based motion-control system, ensuring that the robot could transition between normal driving, obstacle avoidance, and resumed straight-line movement.
Phase 6 – Mechanical Improvements and 3D Printing

14. Additional Chassis Layer Design and Fabrication: Designed and 3D printed an additional mounting layer for the chassis to accommodate the project's hardware and improve component arrangement.

15. Ultrasonic Sensor Mount Design and Fabrication: Designed and 3D printed a dedicated mounting bracket for the ultrasonic sensor to provide a stable and suitable mounting position on the robot.


Phase 7 – Smooth Obstacle Avoidance
16. Mode LEDs and Auto-Start (Stage 4A): Fixed the encoder direction reading, added three mode LEDs (driving, stopped, avoiding) and a 7-second automatic start so the robot can run without a laptop attached.

17. S-Curve Bypass (Stage 5): Replaced the pivot-turn manoeuvre with a continuous S-curve around the obstacle, measured with wheel odometry, so the robot no longer stops and turns on the spot.

18. IMU Integration (Stages 6A and 6): Added the MPU-6050 gyro. Verified its orientation and sign convention on its own, then used it to measure heading during the bypass, where the wheels scrub and encoder heading is least reliable.

19. Route-Frame Control (Stage 7A): Tracked progress along the original route and sideways offset from it, and corrected sign errors in the PI controller and pivot logic found during testing.

20. Arc Bypass Phases (Stage 7B): Built the bypass as four chained phases – curve out, hold, curve back and realign – using gyro heading control.

Phase 8 – Planned-Path Bypass and Final Tuning (Stage 7)
21. Planned Path: The bypass path is now planned once, at the moment the obstacle is confirmed, as a smooth lane change out, a straight pass and a lane change back. It is sized from the measured robot dimensions (80 mm from axle to side, ultrasonic 85 mm ahead of the axle, breadboard overhanging 40 mm at the rear) and the 10 x 10 cm obstacle, then tracked with curvature feedforward, cross-track and heading feedback and a gyro yaw-rate loop.

22. Speed-Scaled Feedforward: Replaced the fixed base PWM with a feedforward that scales with target speed plus a learnt per-motor offset, removing the speed surges at every phase change.

23. Faster Run: Raised the normal speed from 120 to 250 mm/s and the obstacle and bypass speeds to 130 and 140 mm/s, taking the run from about 38 s to about 23 s.

24. Distance Calibration: The robot stopped 33 cm short of the 362 cm mark. COUNTS_PER_REV was recalibrated to 720 (matching the theoretical 120:1 gearbox x 12 counts x 2 edges), after which it stops on the mark.

25. Smooth Braking: Added a timed deceleration ramp into each scheduled stop and a distance-based ramp into the finish line, cutting the motors at about 50 mm/s instead of 250 mm/s without lengthening the run.

26. Gyro Heading for Straight Lines: Testing showed the straight line depended on both wheels being exactly the same size. Heading now comes from the gyro alone, with its zero re-learnt during every 1-second stop.

27. Reliable Start: The gyro zero is measured on the floor just before the auto-start, and the run waits if the robot was moved. The MPU-6050 and I2C bus are reset on every Arduino reset. This fixed runs that swerved at the start after pressing reset.

28. Quick Settings: Route length and cruise speed are set by two values at the top of the sketch.
