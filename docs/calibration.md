# Calibration

`mipe-calibrate` finds out what the rig is, from one run in which the robot moves the magnet and the IMU around:
[runs/calibration.yaml](../runs/calibration.yaml).

```
mipe-calibrate recording.h5 --known runs/known.yaml --magnet 0.040 0 0.300 --output system.yaml
```

`--magnet` is the rough place of the magnet on the flange, in m, as found with a ruler.
[system.md](system.md) describes both files. It takes about ten seconds and says:

```
recording       684541 readings of the magnetometers and 274693 of the IMU, in swing rest array check tumble
magnetometers   25, each finds the magnet alone: 0.15 0.15 0.38 mm apart (sd), and 0.84 mm at most, for sensor 7
  noise         0.36 0.38 0.29 uT in one reading at rest
magnet          42.52 -4.07 297.04 mm on the flange, 0.1597 A m2 if the mean gain is 1
imu             28.42 -4.53 284.68 mm on the flange
gravity         0.35 deg off the z axis of the robot

check           on what no fit has seen
  magnetometers 0.61 uT, near the magnet 1.08 % of the field. The worst is sensor 13, 0.74 uT
  gyroscope     0.044 deg after 2 s
  accelerometer 7.3 mm/s2 in means over 0.4 s
-> system.yaml
```

The section `check` takes no part in the fits. What the finished system leaves unexplained there is how good it is. All
numbers are rms for one axis; the error of the whole vector is 1.7 times as large. "Near the magnet" is where the field
is above 100 uT. If more than 5 % is left over there, nothing is written. Then either the magnet is far from where
`--magnet` says, or a sensor does not work: `--without 13` leaves it out.

## The magnetometers

The robot says how the flange is turned (R) and where it is (t). A magnetometer at the place s reads

```
z = G b(R a, s - R p - t) + o
```

where b is the field of a magnet of 1 A m² with the axis a, which sits at the place p on the flange. The gain G is the
strength of the magnet times the response of the sensor times the turn into its axes. Only the product can be seen.

1. **Each magnetometer alone,** as if there were no others: s, G, o, p and a, 20 unknowns, by least squares over all its
   readings.
2. **One magnet.** All have to find the same one, so how far these are apart says how good the fits are. The mean goes
   on.
3. **Each magnetometer again** for this magnet, with the other 15 unknowns.

At last G is divided by the strength that makes the mean gain of all sensors 1, and split into a symmetric response and
a turn (polar decomposition).

**The start.** At a given place s the readings are linear in the nine products of G and a, so least squares finds these
without a start. That is done at 343 places, 30 mm apart, around the place of the magnet when the sensor read most.
The best one is the start for step 1. On two recordings the fits of all 25 sensors came to the same end when `--magnet`
was 40 mm wrong, in any of 12 directions, and in 593 of 600 cases when it was 80 mm wrong.

The least squares are solved by [Ceres](http://ceres-solver.org) with the method of Levenberg and Marquardt. All
readings have the same weight.

## The IMU

**The gyroscope.** What it adds up over 2 s is its gain times the turn of the flange in its own axes, plus its offset
times the time: linear least squares. The turn of the Earth is added to that of the flange.

**The accelerometer.** The IMU is followed over 0.4 s with the step of [system.md](system.md), the same that a filter
takes, only that it turns as the robot says. That leads it from the place p₋ to p₀ after h = 0.2 s, and to p₊ after
2 h. So does the robot, which has the flange at t with the turn R and the IMU at the place l on it:

```
(p₊ - 2 p₀ + p₋) / h²  =  (t₊ - 2 t₀ + t₋) / h²  +  (R₊ - 2 R₀ + R₋) / h² l
```

Both sides are the growth of the mean velocity from the first 0.2 s to the second. The velocity at the beginning, which
nobody knows, is not in it, and the places of the robot are not differentiated. The unknowns are the response and the
offset of the accelerometer, l, and the direction of gravity, whose size is taken as 9.80665 m/s². The fit begins with
the axes of the gyroscope. With all signs the other way round only the acceleration of the flange would not fit, which
is small beside gravity, so it has to begin on the right side.

With a shorter h the trembling of the arm takes over and draws l towards 0: in two runs by 11 and 21 mm at h = 0.05 s,
by 1 mm at 0.1 s. From 0.2 s on the answer stays the same.

**Its axes.** The gain of the gyroscope is split as that of a magnetometer, and its turn is that of the IMU.

## The noise

The Allan variance at rest. For a magnetometer from one reading to the next. For the IMU from one second to the next,
because the arm trembles: within a second that comes back, whereas the noise of the sensor adds up. The three axes of a
sensor scatter independently of each other.

## What is left

Near the magnet about 1 % of the field is not explained, for each axis. In two runs of the same path nine tenths of its
square were the same, so most of it is neither noise nor the shaking of the arm, which was 0.06 mm (rms). A model with
iron beside the magnet, with an arm that is not exactly where it says, or with magnetometers that are not quite linear
leaves less of it: 0.9, 0.95 and 1.0 %, and 0.7 % with all three.

The place of a magnetometer is where the field of a point explains its readings best. Two runs find it to 0.07 mm, but
that is not how well it is the place of the chip: on a flat board the 25 places came out up to 0.7 mm beside the
drawing, 0.24 mm (rms) up and down, and by the same in both runs.
