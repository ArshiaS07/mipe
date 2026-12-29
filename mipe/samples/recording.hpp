// What a run measured.
#pragma once

#include <mipe/geometry/se3.hpp>
#include <mipe/time/time.hpp>

#include <cstdint>
#include <string>
#include <vector>

namespace mipe {

/// The number of a magnetometer, the same in every file: 32 x board + sensor.
enum class SensorId : std::uint8_t {};

/// How an IMU moved between two moments, along the axes that it had at the first of them.
template <class T>
struct Motion {
    Duration duration;
    Eigen::Vector3<T> angle;     ///< rad, how far it turned, a rotation vector
    Eigen::Vector3<T> velocity;  ///< m/s, the integral of the specific force
};

using Motiond = Motion<double>;

/// What the IMU said of the motion that ends at this time, with its own scales and offsets.
struct ImuReading {
    Motiond motion;
    std::uint8_t clipped;  ///< a bit per axis beyond its range: angle 1 2 4, velocity 8 16 32
};

/// What a magnetometer said, along its own axes, with its own scales and offset.
struct MagnetometerReading {
    SensorId sensor;
    Eigen::Vector3d field;  ///< T
    std::uint8_t clipped;   ///< a bit per axis beyond its range, where the number means nothing
};

/// A stretch of a run in which the arm did one thing.
struct Section {
    std::string name;
    Time start;
    Time end;  ///< no longer within it

    bool contains(Time time) const { return start <= time && time < end; }
};

/// All devices on one time, each in the order of time. docs/recording.md describes the file.
struct Recording {
    std::vector<Stamped<ImuReading>> imu;
    std::vector<Stamped<MagnetometerReading>> magnetometers;
    std::vector<Stamped<SE3d>> robot;  ///< the flange in the robot's base
    std::vector<Section> sections;
};

}  // namespace mipe
