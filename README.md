# mipe

Magneto-inertial pose estimation: finds where a small capsule is and how it is turned. The capsule holds a magnet and an
IMU, and an array of magnetometers beside it reads the magnet's field.

**Under construction.** So far there is the frame, the build with its checks, and the first small part, the times.

## Build

Linux, CMake 3.25, Ninja, GCC 15 and [vcpkg](https://vcpkg.io), as of 24 December 2026 or later:

```
export VCPKG_ROOT=~/vcpkg
git -C $VCPKG_ROOT pull
cmake --workflow --preset release
```

The first build also builds the libraries: Ceres, Eigen and GoogleTest.

## Layout

The library is in `mipe/`, with a folder for each topic. A part is `<part>.hpp`, `<part>.cpp` where it needs one, and
`<part>.test.cpp`, side by side.

```
mipe/time/     when?
```

## Develop

`pre-commit run --all-files` checks the formatting. The presets `host` and `host-clang` run the tests with GCC and Clang
under AddressSanitizer and UBSan, and `tidy` runs clang-tidy 22.1.8 on every file. CI runs all of them.

## License

MIT, see [LICENSE](LICENSE).
