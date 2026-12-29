// A magnetometer, and what it says of a magnet.
#pragma once

#include <mipe/geometry/se3.hpp>
#include <mipe/models/magnet.hpp>
#include <mipe/models/transducer.hpp>
#include <mipe/samples/recording.hpp>

namespace mipe {

struct Magnetometer {
    SensorId id;
    SE3d pose;              ///< in the robot's base
    Transducer transducer;  ///< its offset holds the Earth's field and that of all iron at rest
};

/// What a magnetometer says of a magnet in the robot's base, without noise. If the capsule is at a
/// pose, that is `reading(sensor, pose * system.magnet)`.
template <class T>
Eigen::Vector3<T> reading(const Magnetometer& sensor, const Magnet<T>& magnet) {
    const auto& [_, pose, transducer] = sensor;
    const Eigen::Vector3<T> truth =
        pose.rotation.inverse().matrix() * field(magnet, pose.translation);
    return reading(transducer.response, transducer.offset, truth);
}

}  // namespace mipe
