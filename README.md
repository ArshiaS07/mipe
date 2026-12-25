# mipe

Magneto-inertial pose estimation: finds where a small capsule is and how it is turned. The capsule holds a magnet and an
IMU, and an array of magnetometers beside it reads the magnet's field.

**Under construction.** So far there are the times and the geometry: rotations, poses, and values that are not known
exactly.

## Build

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
```

## Develop

`pre-commit run --all-files` checks the formatting. The presets `host` and `host-clang` run the tests with GCC and Clang
under AddressSanitizer and UBSan, and `tidy` runs clang-tidy 22.1.8 on every file. CI runs all of them.

## License

MIT, see [LICENSE](LICENSE).
