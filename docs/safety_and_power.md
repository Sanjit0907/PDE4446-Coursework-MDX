# Safety and power guidelines

## Power

- The robot runs from **6 x AA batteries** in the chassis.
- For runs, the Arduino is powered from the chassis board's **5 V output into the Arduino's 5 V pin**,
  with a shared ground.
- **Never connect the USB cable and the chassis 5 V feed at the same time.** Two supplies on the
  5 V line can push current back into the laptop's USB port or the regulator.
- Upload code over USB with the chassis 5 V disconnected. Then unplug USB and reconnect the 5 V feed.
- Replace batteries when the robot can't hold 250 mm/s: weak batteries make the motors and the
  speed control behave differently from the tested setup.

## Wiring

- Turn the chassis power off before changing any wiring.
- Check the LEDs each have their 220 ohm resistor; an LED without one can damage the Arduino pin.
- Keep encoder wires away from motor wires to reduce electrical noise.
- The gyro must be fixed flat and firm. A loose gyro picks up vibration as turning.

## Handling during tests

- Keep hands off the robot from reset until it starts: the gyro zero is measured then.
- Run on a clear, flat floor with no drops, edges or loose cables nearby.
- Stand clear of the route. The robot only knows about obstacles directly ahead.
- To stop the robot at once: lift it, or press `x` (or space) in the Serial Monitor when tethered.
  The safety stop triggers at 15 cm but is a backup, not the main way to stop.

## Storage

- Remove the batteries if the robot will not be used for a few days.
- Store it with the ultrasonic sensor protected; its transducers are easily bent.
