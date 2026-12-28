# mipe

Magneto-inertial pose estimation: finds where a small capsule is and how it is turned. The capsule holds a magnet and an
IMU, and an array of magnetometers beside it reads the magnet's field.

**Under construction.** So far there are the geometry (rotations, poses, and values that are not known exactly),
`mipe-plan` and `mipe-run`, which draw the path of a run and drive it, and `mipe-sync`, which puts the measurements of
all devices on one time.

## From a short text to a motion

A robot arm carries the capsule over the magnetometers. What it does is a list of motions:
[`runs/calibration.yaml`](runs/calibration.yaml) shows every unknown of the sensors in one run of about ten minutes,
[`runs/estimation.yaml`](runs/estimation.yaml) is what the estimator is judged by. A second text, `lab.yaml`, says where
the path is and how large the tool with the capsule is. `mipe-run` draws the path from the two, and
[ec-driver](https://github.com/ArshiaS07/ec-driver) checks and drives it:

```
mipe-run runs/estimation.yaml --lab lab.yaml
```

It asks before every motion. [docs/run.md](docs/run.md) describes both texts, what the arm does, and why the calibration
moves as it does.

## From the devices to one recording

Each device has a decoder that writes a table: `magarray-decode`, `capsule-decode` and `ec-decode`. `mipe-sync` makes
one file of the three:

```
mipe-sync --imu capsule.csv --magnetometers board.csv --robot robot.csv --path path.txt --output recording.h5
```

The devices have clocks of their own, and each is late in its own way. The clocks are found from the times of the
messages, the delays from a swing: somewhere in the run one joint of the arm moves to and fro while the others rest. In
[recording.h5](docs/recording.md) every value has the time at which it was true.

A line `# section NAME` in the path begins a section, for example a swing or a loop. `recording.h5` tells when it was
driven. A table can be followed by a file with what its decoder said on the screen, which becomes the attributes of the
device: `--imu capsule.csv capsule.yaml`.

The programs whose names begin with `mipe-` are written in Python and need [uv](https://docs.astral.sh/uv/), which also
fetches the libraries:

```
uv run --project python mipe-sync --help
```

## Build the library

Linux, CMake 3.25, Ninja, GCC 15 and [vcpkg](https://vcpkg.io), as of 24 December 2026 or later:

```
export VCPKG_ROOT=~/vcpkg
git -C $VCPKG_ROOT pull
cmake --workflow --preset release
```

The first build also builds the libraries: Ceres, Eigen and GoogleTest.

## Poses

Two poses cannot be added, but the step from one to another is a vector, just as a duration lies between two moments:

```cpp
#include <mipe/geometry/gaussian.hpp>
#include <mipe/geometry/se3.hpp>

const mipe::SE3d T_base_magnet{mipe::SO3d::exp({0, 0.3, 0}), {0.02, 0, 0.1}};  // rad, m
const Eigen::Vector3d p_base = T_base_magnet * p_magnet;
const Eigen::Vector<double, 6> step = later - T_base_magnet;  // later == T_base_magnet + step
const mipe::Gaussian<mipe::SE3d> pose{T_base_magnet, covariance_of_the_step};
```

A step turns the magnet about its own axes (three numbers, in rad) and moves it along the axes of the robot's base
(three numbers, in m). Vectors, rotations and poses are all a `mipe::Manifold`, and whatever is one can be in a
`mipe::Gaussian`.

## Layout

The library is in `mipe/`, with a folder for each topic. A part is `<part>.hpp`, `<part>.cpp` where it needs one, and
`<part>.test.cpp`, side by side.

```
mipe/geometry/     where, and how sure?
mipe/time/         when?
python/            mipe-plan, mipe-run and mipe-sync
runs/              what the arm can do
docs/              the files that the programs share
testdata/          an example of each
```

## Develop

`pre-commit run --all-files` checks the formatting. The presets `host` and `host-clang` run the tests with GCC and Clang
under AddressSanitizer and UBSan, and `tidy` runs clang-tidy 22.1.8 on every file. In `python/`, `uv run mypy` checks
the types and `uv run pytest` runs the tests. CI runs all of them.

## License

MIT, see [LICENSE](LICENSE).
