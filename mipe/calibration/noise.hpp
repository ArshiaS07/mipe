// How much the readings of a sensor scatter.
#pragma once

#include <Eigen/Core>

#include <span>

namespace mipe {

/// The variance of the white noise in one reading, for each axis of a sensor at rest: the Allan
/// variance of means over `group` readings, times `group`. For white noise alone the size of a
/// group does not matter. What comes and goes within a group, such as a trembling, is not counted,
/// and neither is an offset or a slow drift. Throws std::runtime_error if there are fewer readings
/// than two groups.
Eigen::Vector3d white_noise(std::span<const Eigen::Vector3d> readings, int group);

}  // namespace mipe
