# Simulation

`mipe-simulate` makes the recording that a rig would have made if the robot had driven a path:

```
mipe-simulate path.txt --system system.yaml --output simulated.h5
```

The path is one of [`mipe-plan`](run.md), and the rig is a [system.yaml](system.md). What comes out is a
[recording.h5](recording.md) like that of a real run, so whatever reads one can be tried on a path that no robot has
driven, and on a rig that nobody has built: copy the `system.yaml` of a real one and change it, for a weaker magnet, for
fewer sensors or for more noise. [`testdata`](../testdata) has a small `path.txt` and a `system.yaml` to begin with.

A run of ten minutes takes a second:

```
path            641.7 s, in swing rest array check tumble
imu             256707 motions, 0 of them clipped
magnetometers   639568 readings of 25 sensors, 0 of them clipped
-> simulated.h5
```

The same `--seed` gives the same noise again. Every sensor has a noise of its own: if one is taken out of `system.yaml`,
the others still say what they said before.

## What it does

The recording has

- of the robot, the path as it is: in a real recording too, its rows are where the arm was told to be,
- of the IMU, its motion since the row before, at its `rate`,
- of each magnetometer, the field at its place, at its `rate` from the start of the path on. Sensors with one rate read
  at the same moments.

Every sensor has its `response`, its `offset` and its `noise`, and the offset wanders by `random_walk`. What is beyond
the `range` stays at its end and is marked in `clipped`. The formulas are those of [system.md](system.md), and they are
not written twice: the simulator calls the same functions as the calibration.

**The curve** that the sensors are moved along is a cubic B-spline along the path, with a point every 20 ms. Its place,
its speed and its acceleration have no jumps, which an IMU would feel. It cuts corners: it passes a point by a sixth of
the change of the step there. On the path of a calibration it was 0.003 mm (rms) beside the points, and 0.05 mm at most.
The recording has the path and not the curve, so its rows of the robot are the truth up to this.

## What it leaves out

- **How the devices keep time.** Every row has the time at which it is true. In a real run readings wait until they are
  fetched, and `mipe-sync` takes off what is known of that.
- **The arm does not shake.** At rest the push on a real IMU varied by 0.06 m/s², and here it does by 0.015, its noise.
  In quick turns it was 0.85 and 0.10.
- **Everything is as the model says.** In reality there is iron beside the magnet, and no sensor is quite linear. After
  a real calibration 1 % of the field near the magnet is left over, after a simulated one 0.24 %.

So a simulation shows whether a program does what it should, and how well it can do with this noise. Whether the model
is right, only a real run can show.

## There and back

A simulated run has to lead back to its own rig:

```
mipe-calibrate simulated.h5 --known runs/known.yaml --magnet 0.040 0 0.300 --output found.yaml
```

For the path and the rig of a real calibration, five times with other noise, `found.yaml` had the magnetometers within
0.006 mm and 0.011° of their places, their responses within 0.02 % and their offsets within 0.003 µT (rms for one
axis), the magnet within 0.006 mm, and the IMU within 0.2 mm and 0.002°. Without noise a test comes back to 0.01 mm:
[`mipe-io/round_trip.test.cpp`](../mipe-io/round_trip.test.cpp).
