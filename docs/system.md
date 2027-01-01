# system.yaml, version 1

What the rig is: where every sensor and the magnet are, and what each sensor makes of the truth.
[`mipe-calibrate`](calibration.md) writes it, and everything that needs a number of the rig reads it here.
[`testdata/system.yaml`](../testdata/system.yaml) is a whole one, with five magnetometers.

```yaml
schema: mipe/system
version: 1
made: "mipe-calibrate 0.1.0 from recording.h5, 1.08 % of the field near the magnet left"

magnetometers:                    # a list
  - id: 0                         # 32 x board + sensor, as in recording.h5
    pose:                         # in the robot's base
      position: [-0.4025517, -0.1753754, 0.05333790]
      rotation: [0.6996750, -0.7143167, 0.008102312, 0.01186820]
    response:                     # a perfect sensor has 1 0 0, 0 1 0, 0 0 1
      - [0.9968245, -0.03931007, 0.01519117]
      - [-0.03931007, 1.024283, -0.007677551]
      - [0.01519117, -0.007677551, 0.9818302]
    offset: [-1.102073e-05, -1.858816e-05, 3.941536e-05]
    noise:
      covariance:                 # of one reading
        - [1.291019e-13, 0.000000, 0.000000]
        - [0.000000, 1.415295e-13, 0.000000]
        - [0.000000, 0.000000, 8.476071e-14]
      random_walk: [0.000000, 0.000000, 0.000000]
    range: 0.0003400000
    rate: 40.61519

capsule:                          # the frame whose pose is estimated
  pose: {position: [...], rotation: [...]}      # on the flange of the robot

magnet:                           # a point in the capsule's frame
  position: [...]
  moment: [...]

imu:
  pose: {position: [...], rotation: [...]}      # in the capsule's frame
  gyroscope: {response: [...], offset: [...], noise: {...}, range: 17.45330, rate: 400.0178}
  accelerometer: {...}            # the same names again

gravity: [...]                    # in the robot's base
earth_rate: [...]                 # how the Earth turns the robot's base
```

| | Unit | |
|---|---|---|
| `position` | m | |
| `rotation` | | x, y, z, w, of length 1. It takes a vector from the frame of the thing to the one it is in. All four with the other sign are the same rotation |
| `moment` | A m² | its direction is that from south to north inside the magnet |
| `response` | | the scales on the diagonal, the angles between the axes beside it |
| `offset`, `range` | U | T, rad/s or m/s². A reading beyond the range does not count |
| `covariance` | U² | of one reading, new every time |
| `random_walk` | U²/s | the variance that the offset gains in a second. 0 means that it stays |
| `rate` | Hz | how often the sensor has a new reading. Each magnetometer has a rate of its own, the gyroscope and the accelerometer have the same |
| `gravity` | m/s² | it points down |
| `earth_rate` | rad/s | |

## What a sensor says

```
reading = response * truth + offset + noise
```

The truth is along the sensor's own axes. For the gyroscope it is the rate of the IMU against space, which has that of
the Earth in it. For the accelerometer it is the acceleration less gravity, so at rest it reads 9.8 m/s² upwards. For a
magnetometer it is the field of the magnet alone, that of a point: at the place r from it, with its moment m,

```
B = 1e-7 * (3 (m . r) r / |r|^5 - m / |r|^3)
```

(Jackson, Classical Electrodynamics, 3rd edition, section 5.6.) The Earth's field and that of all iron at rest are in
the offsets of the magnetometers. So the offsets belong to a place: whoever moves the board has to calibrate it again.

[recording.h5](recording.md) has what the IMU adds up in a time dt, a motion: an angle and a velocity, in its axes at the
beginning. For them the offset counts dt times. If the truth is the angle a and the velocity u, the IMU goes from the
turn R, the place p and the velocity v in the robot's base to

```
R' = Exp(-w dt) R Exp(a)
v' = v + R u + g dt
p' = p + (v + v') / 2 * dt
```

with the gravity g and the turn of the Earth w. In between the velocity changes evenly.

## What a reader can count on

- **Every name is there, and no other.** Otherwise a reader refuses the file.
- **A magnetometer that is not in the list is left out,** although it may be in a recording.
- **The mean gain of all magnetometers is 1.** A magnet twice as strong before sensors half as sensitive gives the same
  readings, so only the product can be found, and `moment` is right as far as the sensors are right on average.
- **The response of a magnetometer and of the gyroscope is symmetric.** A turn of the sensor is in its pose. The pose of
  the IMU has the axes of the gyroscope, so that of the accelerometer is not symmetric: it holds the small turn between
  the two.

# known.yaml

What no recording can say, for `mipe-calibrate`. The names and units are those above.
[`runs/known.yaml`](../runs/known.yaml) is that of the rig which this repository was written for.

| | |
|---|---|
| `capsule` | its pose on the flange. The magnet and the IMU are found where they are. Which frame is to be estimated is a choice |
| `magnetometer`, `gyroscope`, `accelerometer` | `range` and `random_walk` for each kind. The range is a setting of the chip. The random walk takes hours at rest to measure |
| `earth_rate` | 7.292e-5 rad/s along the axis of the Earth. It takes the latitude and a compass to turn it into the robot's base. Left at 0 it goes into the offset of the gyroscope, which is then wrong by as much whenever the capsule is turned |
