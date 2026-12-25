// Poses.
#pragma once

#include <mipe/geometry/so3.hpp>

namespace mipe {

/// A pose, or a rigid motion. T_a_b takes a point from frame b to frame a: p_a = T_a_b * p_b.
///
/// The first three coordinates of a step are those of SO3, in frame b. The last three move the
/// origin of b along the axes of a. So the covariance of a magnet's position is in m^2 along the
/// axes of the robot's base, and its turn about its own axis, which does not change its field, is
/// one coordinate.
template <class T>
struct SE3 {
    SO3<T> rotation;
    Eigen::Vector3<T> translation = Eigen::Vector3<T>::Zero();

    SE3 inverse() const {
        const SO3<T> ba = rotation.inverse();
        return {ba, -(ba * translation)};
    }

    template <class U>
    SE3<U> cast() const {
        return {rotation.template cast<U>(), translation.template cast<U>()};
    }

    friend SE3 operator*(const SE3& ab, const SE3& bc) {
        return {ab.rotation * bc.rotation, ab * bc.translation};
    }
    friend Eigen::Vector3<T> operator*(const SE3& ab, const Eigen::Vector3<T>& p) {
        return ab.rotation * p + ab.translation;
    }

    friend SE3 operator+(const SE3& t, const Eigen::Vector<T, 6>& step) {
        return {t.rotation + step.template head<3>(), t.translation + step.template tail<3>()};
    }
    friend Eigen::Vector<T, 6> operator-(const SE3& to, const SE3& from) {
        Eigen::Vector<T, 6> step;
        step << to.rotation - from.rotation, to.translation - from.translation;
        return step;
    }
};

using SE3d = SE3<double>;

}  // namespace mipe
