// What the rig is: where every sensor and the magnet are, and what each sensor makes of the truth.
#pragma once

#include <mipe/geometry/se3.hpp>
#include <mipe/models/imu.hpp>
#include <mipe/models/magnet.hpp>
#include <mipe/models/magnetometer.hpp>

#include <vector>

namespace mipe {

/// docs/system.md describes the file.
struct System {
    std::vector<Magnetometer> magnetometers;
    SE3d capsule;    ///< on the flange. The frame whose pose is estimated
    Magnetd magnet;  ///< in the capsule's frame
    Imu imu;
    Earth earth;
};

}  // namespace mipe
