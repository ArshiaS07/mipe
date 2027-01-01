# A run, and the lab

What the arm does stands in two short texts. The text of a run lists its motions and is the same on every table.
`lab.yaml` says where they take place, and with which tool. Both have lengths in mm, angles in degrees and times in s.
Places are as seen from the base of the robot.

## With the robot

```
mipe-run runs/estimation.yaml --lab lab.yaml
```

draws the path, makes a folder for the run and then moves the arm twice. The folder lies beside `lab.yaml` and is
called after the time and the text, for example `2027-01-10_14-05-30_estimation`. `--output FOLDER` takes another one.
`ec-play` asks before each motion:

1. The arm goes to a place 100 mm over the origin, straight down to the origin, and switches its servos off. Nobody
   checks the way to that first place, so bring the arm above the origin yourself.
2. With the servos off there is time to put the magnetometers under the tool. After the next yes the arm drives the path
   and comes back to the origin, and all devices that stand in `lab.yaml` are recorded in `raw/`. It does not start
   before each of them has sent something.

`--speed 50` takes twice the time for everything, the rests too. For a recording leave the speed on the pendant at
100 %: `path.txt` has the times at which the arm is to be somewhere, and `mipe-sync` refuses a recording that does not
keep them.

Ctrl-C stops the arm. The programs of [ec-driver](https://github.com/ArshiaS07/ec-driver) and
[pl-record](https://github.com/ArshiaS07/pl-record) must be in the `PATH`.

## Without it

```
mipe-plan runs/estimation.yaml --lab lab.yaml --output path.txt
```

only draws the path and prints how much room the magnet needs. It knows `--speed` as well. `ec-plan` then says whether
the arm can follow the path. `path.txt` has the pose of the flange every 0.02 s (at 100 %), in the
[format of ec-driver](https://github.com/ArshiaS07/ec-driver/blob/main/docs/path-file.md). A line `# section NAME`
begins a section at the next pose, and the next such line ends it, also `# section` without a name. So `mipe-sync` can
tell when the arm drove it. [`testdata/path.txt`](../testdata/path.txt) is an example, and
[`mipe-simulate`](simulation.md) makes a recording of a path without the robot.

## lab.yaml

```yaml
origin: [-450, -100, 385]
lowest: 385
turn: 90
magnet: [40, 0, 300]
tool:
  from: [-20, -20, 0]
  to: [45, 20, 300]
robot:
  address: 192.168.1.200
  arm: arm.yaml
magnetometers: /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
capsule: /dev/serial/by-id/usb-capsule_imu_318D35663435-if00
```

| | |
|---|---|
| `origin` | The flange where the path begins and ends, as the pendant shows it while its tool is the flange. Move this point and the whole path moves with it |
| `lowest` | The lowest height of the flange at which the hanging tool is still safe. `mipe-plan` looks at every pose of the finished path, and writes nothing if a corner of the tool comes lower than that |
| `turn` | How the flange is turned while the tool hangs straight down: `rz` on the pendant, where `rx` is 180 and `ry` is 0 |
| `magnet` | The middle of the magnet as seen from the flange, z along the tool |
| `tool` | Two opposite corners of a box around the whole tool, as seen from the flange. The edge of a leaning tool comes lower than its middle, and the path is lifted by as much |
| `robot` | For `mipe-run`: the address, and the lengths of this arm as `ec-info --save` wrote them. The file is looked for beside `lab.yaml` |
| `magnetometers`, `capsule` | For `mipe-run`: the serial ports. A device that is left out is not recorded |

Each table has its own `lab.yaml`, outside of this repository. [`testdata/lab.yaml`](../testdata/lab.yaml) is an example.

None of the programs knows what stands around the arm.

## The text of a run

```yaml
sections:
  - {shape: swing}
  - {shape: rest, seconds: 20}
  - {shape: weave, name: array, height: [0, 40], loops: [29, 27, 5]}
```

Every section has a `shape`, if you like a `name` of its own, and those numbers that are to be other than these:

| `shape` | What the arm does | Its numbers |
|---|---|---|
| `swing` | Joint 1 alone goes to and fro | `height` 15, `angle` 5 to each side, `period` 3, `times` 4 |
| `rest` | Nothing | `height` 15, `seconds` |
| `weave` | The magnet goes to and fro in x, y and height, each in loops of its own. Meanwhile the tool leans to all sides and turns | `height` from and to, `size` 160 and 140 in x and y, `loops` 7, 6 and 4 in x, y and height, `lean` 20 and `turn` 90 to each side, `speed` 40, `turning` 20 |
| `tumble` | The flange stays where it is. The tool leans away from the robot and turns, and rests once in each lean with each turn | `height` 100, `leans` 0, 40, 80 and 110, `turns` -150, -90, … 150, `seconds` 3 in each, `speed` 400, `turning` 60 |

`height` is counted from the origin upwards. The magnet moves no faster than `speed`, in mm/s, and the tool turns no
faster than `turning`, in degrees/s. `rest` always needs its `seconds`, and `weave` its `height`. A `weave` of only one
or two loops has sharp corners, which `ec-plan` and `ec-play` refuse.

This is so in every path:

- It begins and ends at the origin.
- Every section begins and ends with the tool hanging straight down over the origin, so the ways between them go up and
  down only.
- Everything begins and ends softly, within a second. The arm rests for 0.5 s before each section.

## Why the calibration looks like this

[`runs/calibration.yaml`](../runs/calibration.yaml) is one run for all unknowns: place, axes and response of each
magnetometer, the axes and offsets of the IMU, the place of the magnet, and the delays. A motion shows an unknown only
if another value of it would give other measurements. From this follow the rules for such a path:

| Rule | Because | Here |
|---|---|---|
| Turn about several axes, and far | If the tool always hangs straight down, a higher magnet and lower sensors look the same. Turning about one axis only never shows the position along that axis [1]. The error falls with the size of the turns and with the angle between their axes [2] | `weave` leans and turns, `tumble` even more |
| Let gravity pull from all sides | Only then an offset of the accelerometer differs from a wrong scale. Without a robot 36 to 50 attitudes of 1 to 4 s are recommended [3]. Here the robot knows the attitude, so 24 will do | `tumble` |
| Go close, over all sensors | The field falls with the third power of the distance, so a small error of a place shows only nearby | `array` |
| Change the speed | While a sensor turns evenly, nobody sees that it is late [1] | `swing` |
| Move softly | A knock makes the arm swing, and the robot does not report that [4] | everywhere |
| Keep a part for the check | The calibration always fits the data that it was made from | `check` |

One motion cannot do all of it. Close to the sensors the arm can lean the tool by some 30 degrees, which is too little for
the accelerometer. Higher up it can lean further, but there the field is weak.

1. Y. Yang, P. Geneva, K. Eckenhoff, G. Huang, ["Degenerate motion analysis for aided INS with online spatial and
   temporal sensor calibration"](https://pgeneva.com/downloads/preprints/Yang2019RAL.pdf), IEEE Robotics and Automation
   Letters 4(2), 2019, Table I
2. R. Y. Tsai, R. K. Lenz, ["A new technique for fully autonomous and efficient 3D robotics hand/eye
   calibration"](https://kmlee.gatech.edu/me6406/handeye.pdf), IEEE Transactions on Robotics and Automation 5(3), 1989,
   "Steps to improve accuracy"
3. D. Tedaldi, A. Pretto, E. Menegatti, ["A robust and easy to implement method for IMU calibration without external
   equipments"](https://albertopretto.altervista.org/papers/tpm_icra2014.pdf), ICRA 2014, "Complete procedure"
4. Kalibr, ["Camera-IMU calibration"](https://github.com/ethz-asl/kalibr/wiki/camera-imu-calibration): "try to excite
   all IMU axes (rotation and translation)", "avoid shocks"
