// A magnet, and the field that it makes.
#pragma once

#include <mipe/geometry/se3.hpp>

#include <cmath>
#include <type_traits>

namespace mipe {

/// A magnet small enough to be a point.
template <class T>
struct Magnet {
    Eigen::Vector3<T> position;  ///< m
    Eigen::Vector3<T> moment;    ///< A m^2
};

using Magnetd = Magnet<double>;

/// A magnet that frame b carries, as frame a sees it.
template <class T, class U>
Magnet<std::common_type_t<T, U>> operator*(const SE3<T>& ab, const Magnet<U>& magnet) {
    const Eigen::Matrix3<T> turn = ab.rotation.matrix();
    return {turn * magnet.position + ab.translation, turn * magnet.moment};
}

/// The field of a magnet at a place, in T, both seen from the same frame.
/// Jackson, Classical Electrodynamics, 3rd ed., section 5.6: (mu0 / 4 pi) (3 n (n . m) - m) / r^3
template <class T, class U>
Eigen::Vector3<std::common_type_t<T, U>> field(const Magnet<T>& magnet,
                                               const Eigen::Vector3<U>& place) {
    using std::sqrt;
    using Number = std::common_type_t<T, U>;
    constexpr double kMu0By4Pi = 1e-7;  // T m/A, true to 1e-9: CODATA 2022
    const Eigen::Vector3<Number> r = place - magnet.position;
    const Number r2 = r.squaredNorm();
    const Number r5 = r2 * r2 * sqrt(r2);
    return kMu0By4Pi / r5 * (3.0 * r.dot(magnet.moment) * r - r2 * magnet.moment);
}

}  // namespace mipe
