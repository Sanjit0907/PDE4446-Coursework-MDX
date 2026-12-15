# Calibration guide

Four calibrations keep the robot accurate. Redo them after changing wheels, tyres, the chassis
layout or the gyro mounting.

## 1. Distance: COUNTS_PER_REV

Sets how many encoder counts make one wheel revolution. If it is wrong, every distance is wrong:
the robot stops short or long, and the stops and bypass happen in the wrong places.

**Theory.** 12 counts per motor revolution x 120:1 gearbox = 1440 counts per wheel revolution on
both edges of both channels. Counting both edges of one channel gives half of that: **720**.

**Push test (quick check).**

1. Open the Serial Monitor at 115200 baud, line ending "No line ending".
2. With the robot idle, press `r`. The monitor prints
   `# ENCODERS + JOURNEY RESET - push 1 m, JOURNEY_MM should read 1000`.
3. Push the robot by hand exactly 1 m along a tape measure, keeping it straight.
4. Read `JOURNEY_MM` in the telemetry line. It should be close to 1000.

**Full-route test (most accurate).** Run the full route and measure where it really stopped:

```
new COUNTS_PER_REV = old COUNTS_PER_REV x ROUTE_LENGTH_MM / real distance travelled
```

Example from our testing: with 657 the robot stopped at 3290 mm on a 3620 mm route.
657 x 3620 / 3290 = 723, which confirmed the theoretical 720.

## 2. Turning: TRACK_WIDTH_MM

The distance between the two wheels, 148 mm. It converts the difference in wheel travel into
turning. The gyro now provides the heading, but the track width still affects the wheel speed
difference used for steering.

**Built-in check.** After every bypass the sketch prints a line like:

```
# turning: gyro 82 deg, wheels 84 deg, ratio 1.024
```

A ratio between 0.95 and 1.05 is fine. If it is outside that, the sketch suggests a new value:
`try TRACK_WIDTH_MM = …`. Use the average suggestion over two or three runs.

## 3. Gyro zero (automatic)

The gyro reads a small value even when still (its bias). The sketch handles this itself:

- It measures the bias on the floor 1.5 s before the auto-start. The monitor prints
  `# GYRO ZEROED ON THE FLOOR: <bias>  spread <N>`.
- A still robot gives a small spread. If the spread is over 150, the robot was moved, and it
  tries again in 3 s.
- It re-learns the bias during every 1-second stop.

To re-zero by hand while idle, press `g` and keep the robot still.

## 4. Bypass clearance (live keys)

If the bypass passes too close to the box, or too wide, tune it from the Serial Monitor without
re-uploading:

| Key | Changes | Step |
|---|---|---|
| `u` / `i` | Side gap to the box: smaller / larger | 5 mm |
| `n` / `m` | Gap to the box's far corner on the way back: smaller / larger | 5 mm |
| `j` / `k` | Return curve: shorter / longer | 20 mm |
| `v` | Prints the current values | – |

The new values last until the next reset. Press `v` and copy the printed lines into the sketch to
keep them.

## Calibration record

| Date | Item | Old value | New value | Reason |
|---|---|---|---|---|
| 11 Dec 2026 | COUNTS_PER_REV | 657 | 720 | Stopped 33 cm short of the 3620 mm mark |
