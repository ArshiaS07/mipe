// What the rig is, found from one run in which a robot moves the magnet around the magnetometers.
#pragma once

#include <mipe/models/system.hpp>
#include <mipe/samples/recording.hpp>

#include <span>
#include <string>
#include <vector>

namespace mipe {

/// What no recording can say. docs/system.md describes the file.
struct Known {
    struct Kind {
        double range;                 ///< U
        Eigen::Vector3d random_walk;  ///< U^2/s
    };
    SE3d capsule;  ///< on the flange
    Kind magnetometer;
    Kind gyroscope;
    Kind accelerometer;
    Eigen::Vector3d earth_rate;  ///< rad/s, in the robot's base
};

/// What the system leaves unexplained in the sections that no fit has seen, rms for each axis.
struct Check {
    double field;              ///< T
    std::vector<double> each;  ///< T, the same for each magnetometer, in the order of the system
    double near;               ///< as a part of the field, above 100 uT. NaN if it never was
    double turn;               ///< rad, of what the gyroscope adds up over 2 s
    double acceleration;       ///< m/s^2, of the accelerometer's means over 0.4 s
};

struct Calibration {
    System system;
    /// The magnet as each magnetometer sees it alone, in the order of the system. All should be the
    /// same.
    std::vector<Magnetd> magnets;
    Check check;
};

/// Finds the system from a recording. It needs a section named "rest", in which nothing moves, and
/// others that turn the flange about all axes and take the magnet past every magnetometer. `magnet`
/// is its rough place on the flange, in m. The sections named in `unseen` take no part and are left
/// for the check.
///
///   1. Each magnetometer alone: its place, what it makes of the field, and where the magnet sits.
///   2. One magnet, the mean of these.
///   3. Each magnetometer again, for this magnet.
///   4. The IMU, and the noise of all sensors at rest.
///
/// Only the product of the magnet's strength and the gain of the sensors can be seen. The mean gain
/// of all magnetometers is taken as 1.
///
/// Throws std::runtime_error if the recording does not have what it takes.
Calibration calibrate(const Recording& recording, const Known& known, const Eigen::Vector3d& magnet,
                      std::span<const std::string> unseen);

}  // namespace mipe
