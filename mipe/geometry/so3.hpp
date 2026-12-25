// Rotations.
#pragma once

#include <Eigen/Geometry>

#include <cmath>

namespace mipe {

/// A rotation. R_a_b takes a vector from frame b to frame a: v_a = R_a_b * v_b.
///
/// R_a_b + step turns on by a rotation vector in frame b, and R2 - R1 is the step from R1 to R2.
template <class T>
class SO3 {
public:
    SO3() = default;

    /// From a quaternion of length 1 up to rounding.
    explicit SO3(const Eigen::Quaternion<T>& q) : q_(q.normalized()) {}

    /// The rotation about the axis v by the angle |v|.
    static SO3 exp(const Eigen::Vector3<T>& v) {
        using std::cos, std::sin, std::sqrt;
        const T angle2 = v.squaredNorm();
        if (angle2 > T(0)) {
            const T angle = sqrt(angle2);
            const T half = angle / T(2);
            return SO3(Eigen::Quaternion<T>(cos(half), sin(half) / angle * v));
        }
        // Autodiff needs this case: at 0 exp has a derivative, but sqrt has none.
        return SO3(Eigen::Quaternion<T>(T(1), v / T(2)));
    }

    /// The rotation vector, with an angle of at most pi.
    Eigen::Vector3<T> log() const {
        using std::atan2, std::sqrt;
        // q and -q are the same rotation. The one with w >= 0 turns by at most pi.
        const T sign = q_.w() < T(0) ? T(-1) : T(1);
        const T cos_half = sign * q_.w();
        const Eigen::Vector3<T> v = sign * q_.vec();
        const T sin2_half = v.squaredNorm();
        if (sin2_half > T(0)) {
            const T sin_half = sqrt(sin2_half);
            return T(2) * atan2(sin_half, cos_half) / sin_half * v;
        }
        return T(2) * v;
    }

    SO3 inverse() const { return SO3(q_.conjugate()); }

    const Eigen::Quaternion<T>& quaternion() const { return q_; }
    Eigen::Matrix3<T> matrix() const { return q_.toRotationMatrix(); }

    template <class U>
    SO3<U> cast() const {
        return SO3<U>(q_.template cast<U>());
    }

    friend SO3 operator*(const SO3& ab, const SO3& bc) { return SO3(ab.q_ * bc.q_); }
    friend Eigen::Vector3<T> operator*(const SO3& ab, const Eigen::Vector3<T>& v) {
        return ab.q_ * v;
    }

    friend SO3 operator+(const SO3& r, const Eigen::Vector3<T>& step) { return r * exp(step); }
    friend Eigen::Vector3<T> operator-(const SO3& to, const SO3& from) {
        return (from.inverse() * to).log();
    }

private:
    Eigen::Quaternion<T> q_ = Eigen::Quaternion<T>::Identity();
};

using SO3d = SO3<double>;

}  // namespace mipe
