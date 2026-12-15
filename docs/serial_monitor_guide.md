# Serial monitor guide

How to watch and control the robot from the Arduino Serial Monitor while it is tethered on the bench.

**Settings:** 115200 baud, line ending **No line ending**. Type a key and press Enter.

## Commands

| Key | Action | When |
|---|---|---|
| `w` | Start the sequence now (skip the 7 s wait) | Idle |
| `x` or space | Stop and cancel | Any time |
| `+` / `-` | Cruise speed up / down by 10 mm/s (40 to 280) | Idle; lasts until reset |
| `r` | Reset encoders and journey distance (push test) | Idle |
| `g` | Re-measure the gyro zero; keep the robot still | Idle |
| `u` / `i` | Side gap to the box: 5 mm smaller / larger | Any time |
| `n` / `m` | Far-corner gap: 5 mm smaller / larger | Any time |
| `j` / `k` | Return curve: 20 mm shorter / longer | Any time |
| `v` | Print the current bypass values | Any time |
| `p` | Telemetry on / off | Any time |

## Start-up messages

| Message | Meaning |
|---|---|
| `# MPU-6050 DETECTED - BIAS: …` | Gyro found and zeroed at power-up |
| `# MPU-6050 NOT DETECTED - ENCODER FALLBACK` | No gyro: check SDA A4, SCL A5, VCC, GND |
| `# COUNTS PER REV: 720` | The distance calibration in use |
| `# AUTO START IN …` | Counting down to the start |
| `# GYRO ZEROED ON THE FLOOR: … spread …` | Zero taken just before the start; a small spread is good |
| `# ROBOT MOVED DURING GYRO ZERO` | It was touched; it tries again in 3 s |

## Messages during a run

| Message | Meaning |
|---|---|
| `# STAGE 7 STARTED` | The run has begun |
| `# STOP n …` / `# RESUMING FORWARD MOVEMENT` | A timed stop begins / ends |
| `# OBSTACLE DETECTED - SLOWING` | Box confirmed at 50 cm |
| `# ===== BYPASS START =====` + plan lines | The bypass path was planned; shows the pass offset and planned gap |
| `# ===== BYPASS COMPLETE =====` | Back on the line |
| `# turning: gyro …, wheels …, ratio …` | Calibration check of the track width |
| `# THREE STOPS COMPLETE - CONTINUING STRAIGHT` | All three stops done |
| `# FINISH: …` | Route length reached |
| `# SAFETY STOP` / `# SAFETY STOP CLEARED` | Something closer than 15 cm / path clear again |

## Telemetry line

Printed every 200 ms while telemetry is on, as comma-separated name–value pairs, for example:

```
STATE,DRIVING,PHASE,…,DIST_CM,87.4,HEAD,0.3,JOURNEY_MM,1250,LAT,-2.1,…
```

| Field | Meaning |
|---|---|
| `STATE` | Current mode |
| `PHASE` | Bypass phase (out, pass, back, realign) when avoiding |
| `DIST_CM` | Ultrasonic distance, or `none` |
| `HEAD` | Heading relative to the start, degrees |
| `JOURNEY_MM` | Distance travelled along the route |
| `LAT` | Sideways distance from the route line, mm (left positive) |

Copy the monitor output into a text file to keep a log of a test.
