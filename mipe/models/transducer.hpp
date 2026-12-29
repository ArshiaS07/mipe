// A sensor with three axes, and what it makes of the truth. The same for a magnetometer, a
// gyroscope and an accelerometer: U is the unit, T, rad/s or m/s^2.
#pragma once

#include <Eigen/Core>
#include <Eigen/LU>

#include <type_traits>

namespace mipe {

/// How the readings scatter.
struct Noise {
    Eigen::Matrix3d covariance;   ///< U^2, of one reading, new every time
    Eigen::Vector3d random_walk;  ///< U^2/s, the variance that the offset gains in a second
};

struct Transducer {
    Eigen::Matrix3d response;  ///< the scale of each axis and the angles between them, near 1
    Eigen::Vector3d offset;    ///< U
    Noise noise;
    double range;  ///< U, a reading beyond it does not count
    double rate;   ///< Hz
};

/// What a sensor says to a truth along its own axes, without noise.
template <class R, class O, class T>
Eigen::Vector3<std::common_type_t<R, O, T>> reading(const Eigen::Matrix3<R>& response,
                                                    const Eigen::Vector3<O>& offset,
                                                    const Eigen::Vector3<T>& truth) {
    return response * truth + offset;
}

/// The other way round: the truth that a sensor says something of.
template <class R, class O, class T>
Eigen::Vector3<std::common_type_t<R, O, T>> truth(const Eigen::Matrix3<R>& response,
                                                  const Eigen::Vector3<O>& offset,
                                                  const Eigen::Vector3<T>& reading) {
    return response.inverse() * (reading - offset);
}

}  // namespace mipe
