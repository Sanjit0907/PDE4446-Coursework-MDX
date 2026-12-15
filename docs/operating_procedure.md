# Operating procedure

How to set up and run the stage 7 program (`src/stage7_path_bypass`) for a full assessed run.

## Before the run

| Check | How | Why |
|---|---|---|
| Batteries | Fresh or fully charged 6 x AA | Low batteries make the motors weaker, and the speed loop runs out of power at 250 mm/s |
| Wheels | Free of dust and hair, both tyres seated | A dirty or loose tyre changes the wheel's effective size |
| Sensor mount | Ultrasonic sensor facing straight ahead, not tilted down | A tilted sensor sees the floor as an obstacle |
| Wiring | No loose jumpers on the breadboard, gyro flat and firmly fixed | A loose gyro reads vibration as turning |
| Route | Start mark, 3620 mm stop mark, box on the line | The obstacle must be on the route line |
| Cable | USB unplugged | A trailing cable pulls the robot off line (test T3) |

## Uploading

1. Connect the USB cable. Do **not** have the chassis 5 V feed connected at the same time.
2. Open `src/stage7_path_bypass/stage7_path_bypass.ino` in the Arduino IDE.
3. Select **Tools → Board → Arduino Uno** and the correct port.
4. Click **Upload**. Check the output says "Global variables use …" well under 2048 bytes.
5. Unplug the USB cable and connect the chassis 5 V feed.

## Starting a run

1. Place the robot on the start mark, centred on the line, pointing along it.
2. Press the Arduino's reset button.
3. **Take your hands off.** The green LED blinks for 7 seconds.
4. About 1.5 s before the start, the robot measures the gyro's zero. It must be completely still.
   If it was moved, it waits 3 s and measures again.
5. The robot starts on its own after 7 s.

## During the run

| You see | It means |
|---|---|
| Green | Driving normally at 250 mm/s |
| Red | One of the three 1-second timed stops |
| Green + yellow | Box detected at 50 cm, slowing to 130 mm/s |
| Yellow | Driving the S-curve around the box |
| Red + yellow | Safety stop: something closer than 15 cm |
| Green solid at the end | Route complete |
| Red blinking | Fault |

Do not touch the robot or the box while it runs.

## After the run

1. Measure where the robot stopped compared with the 3620 mm mark.
2. Measure how far the robot's centre is from the line.
3. Note the run time and whether the robot touched the box.
4. Record the results in `docs/testing_and_results.md`.

## Changing the route length or speed

Edit the two values at the top of the sketch, then upload again:

```cpp
#define ROUTE_LENGTH_MM     3620   // start mark to stop line, in mm
#define CRUISE_SPEED_MMPS   250    // normal speed, 150 to 280 mm/s
```
