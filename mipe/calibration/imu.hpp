// Where the IMU sits on the flange and what it makes of the motion, found by moving it with a
// robot.
#pragma once

#include <mipe/models/system.hpp>
#include <mipe/samples/recording.hpp>

#include <span>

namespace mipe {

/// The IMU as the flange sees it, and which way is down.
struct ImuFit {
    Eigen::Matrix3d gyroscope;         ///< from a rate of the flange in its own axes to the reading
    Eigen::Vector3d gyroscope_offset;  ///< rad/s
    Eigen::Matrix3d accelerometer;     ///< the same for a specific force
    Eigen::Vector3d accelerometer_offset;  ///< m/s^2
    Eigen::Vector3d position;              ///< on the flange, m
    Eigen::Vector3d gravity;               ///< in the robot's base, m/s^2
};

/// Least squares over some sections of a recording.
///
/// The gyroscope: what it adds up over 2 s is its gain times the turn of the flange, plus its
/// offset times the time. That is linear.
///
/// The accelerometer: its motions lead from place to place, by the step with which a filter follows
/// an IMU, `moved`. The mean velocity over 0.2 s has to grow to that over the next 0.2 s as the
/// places of the robot say. For that the velocity at the beginning makes no difference, which
/// nobody knows, the places of the robot are not differentiated, and a trembling averages out on
/// both sides alike.
ImuFit fit_imu(const Recording& recording, std::span<const Section> sections,
               const Eigen::Vector3d& earth_rate);

/// How far the IMU of a system is from the robot, rms for each axis.
struct ImuError {
    double turn;          ///< rad, of what the gyroscope adds up over 2 s
    double acceleration;  ///< m/s^2, from the mean velocity over 0.2 s to that over the next 0.2 s
};
ImuError error_of(const System& system, const Recording& recording,
                  std::span<const Section> sections);

}  // namespace mipe
