# recording.h5, version 1

What all devices measured in one run, on one time: that of the PC. An HDF5 file with a group for each device, which has
a data set for each quantity and a row for each measurement:

```
recording.h5                   schema, version, made
├── imu                        started, rows, gaps, …
│   ├── time        N          [ns]     the end of the motion
│   ├── duration    N          [ns]     time - duration is its beginning
│   ├── angle       N × 3      [rad]    how far the sensor turned, a rotation vector along its own axes
│   ├── velocity    N × 3      [m/s]    integral of the specific force, in the axes at the beginning
│   └── clipped     N                   gyroscope x, y, z: 1, 2, 4. Accelerometer x, y, z: 8, 16, 32
├── magnetometers              started, rows, gaps, …
│   ├── time        N          [ns]     when the field was so
│   ├── sensor      N                   32 × board + sensor
│   ├── field       N × 3      [T]      along the sensor's own axes, 8000 counts are 1 gauss
│   └── clipped     N                   x, y, z: 1, 2, 4
└── robot                      started, rows, gaps, …
    ├── time        N          [ns]     when the arm was there
    ├── position    N × 3      [m]      of the flange, in the frame of the base
    ├── rotation    N × 4               from the flange to the base, a unit quaternion x, y, z, w
    └── sections                        of the path that the arm drove, a row for each
        ├── name    N                   text, UTF-8
        ├── start   N          [ns]
        └── end     N          [ns]
```

Times are 64-bit integers with a sign, `sensor` and `clipped` are bytes, everything else is a 64-bit float. A data set
with a unit has it in its attribute `units`.

## What a reader can count on

- **All times are on one clock, the steady clock of the PC,** and the delays of the devices are already taken off. The
  clock has no fixed relation to the time of day. The delays were measured against the IMU, so if the IMU itself is late,
  all times are late by the same.
- **The rows of a group stand in the order of time.** Several magnetometers can have the same time.
- **A motion of the IMU begins where the one before ended,** to the nanosecond. If not, motions are missing in
  between. Nothing is filled in.
- **The numbers are as the devices gave them.** Offset, scale and place of a sensor are in the description of the system,
  not here.
- **A clipped axis was outside its range.** The number of a magnetometer is of no use there and can have the wrong sign.
  An axis of the IMU moved more than its number says. The other axes of the row are good.
- **`rotation` takes a vector from the frame of the flange to that of the base:** `v_base = rotation * v_flange`. With
  `position` it is the pose `T_base_flange`, so a point is `p_base = rotation * p_flange + position`.
- **Its sign can change from one row to the next.** q and -q are the same rotation.
- **The place is where the arm was told to be.** It is moved in time to when the arm got there, but it is not a
  measurement of the arm.
- There can be no sections at all. They can have gaps between them, but they do not overlap.

## Attributes

| Where | | |
|---|---|---|
| the file | `schema` | `mipe/recording` |
| | `version` | 1. A reader refuses any other |
| | `made` | by which program, and from which files |
| each device | `gaps`, `missing [s]` | how often it was silent, and for how long together. For the IMU every motion counts, for the others a silence of more than 0.1 s |
| | anything else | what its decoder said about the table: `started`, `rows`, ranges, what was lost |

Only `schema` and `version` are for programs. The others are for people. What [`mipe-simulate`](simulation.md) makes has
those of the file, and none of a device.

## Example

[recording.h5](../testdata/recording.h5) is a small file with a few rows of everything. Every program that writes or
reads recordings is tested with it.
