#include <mipe/geometry/so3.hpp>

#include <ceres/jet.h>
#include <gtest/gtest.h>
#include <unsupported/Eigen/MatrixFunctions>

#include <cmath>
#include <numbers>
#include <random>
#include <vector>

namespace mipe {
namespace {

using Eigen::Matrix3d, Eigen::Vector3d;

constexpr double kPi = std::numbers::pi;

/// The matrix with cross_matrix(v) * w = v x w.
template <class T>
Eigen::Matrix3<T> cross_matrix(const Eigen::Vector3<T>& v) {
    return Eigen::Matrix3<T>{{T(0), -v.z(), v.y()}, {v.z(), T(0), -v.x()}, {-v.y(), v.x(), T(0)}};
}

double largest(const auto& matrix) {
    return static_cast<double>(matrix.cwiseAbs().maxCoeff());
}

/// Rotation vectors in random directions, with angles that come as close as 1e-12 to 0 and to pi.
/// No angle is used twice: how a result is rounded depends on it, so one alone can be lucky.
std::vector<Vector3d> rotation_vectors() {
    std::mt19937_64 rng(1);
    std::normal_distribution<double> normal;
    std::uniform_real_distribution<double> exponent(std::log(1e-12), std::log(kPi / 2));
    std::vector<Vector3d> vectors;
    for (int i = 0; i < 200; ++i) {
        const Vector3d axis = Vector3d{normal(rng), normal(rng), normal(rng)}.normalized();
        const double angle = std::exp(exponent(rng));
        vectors.emplace_back(angle * axis);
        vectors.emplace_back((kPi - angle) * axis);
    }
    return vectors;
}

TEST(SO3, ExpIsTheMatrixExponential) {
    for (const Vector3d& v : rotation_vectors()) {
        const Eigen::Matrix3<long double> truth =
            cross_matrix<long double>(v.cast<long double>()).exp();
        EXPECT_LT(largest(SO3d::exp(v).matrix().cast<long double>() - truth), 2e-15) << v;
    }
}

TEST(SO3, LogGivesTheVectorOfExpBack) {
    for (const Vector3d& v : rotation_vectors()) {
        EXPECT_LT((SO3d::exp(v).log() - v).norm(), 1e-15 * v.norm()) << v;
    }
}

TEST(SO3, LogTakesTheShorterWay) {
    for (const Vector3d& v : rotation_vectors()) {
        const Vector3d other_way_round = v - 2 * kPi * v.normalized();
        EXPECT_LT((SO3d::exp(other_way_round).log() - v).norm(), 4e-15) << v;
    }
}

TEST(SO3, DoesWhatItsMatrixDoes) {
    const SO3d a = SO3d::exp({0.3, -1.2, 0.7});
    const SO3d b = SO3d::exp({2.0, 0.4, -0.5});
    const Vector3d v{1, 2, 3};
    EXPECT_LT(largest((a * b).matrix() - a.matrix() * b.matrix()), 1e-15);
    EXPECT_LT(largest(a.inverse().matrix() - a.matrix().transpose()), 1e-15);
    EXPECT_LT((a * v - a.matrix() * v).norm(), 2e-15);
}

TEST(SO3, AStepTurnsAboutTheAxesOfTheInnerFrame) {
    // After a quarter turn about z, its own x axis points along y.
    const SO3d quarter = SO3d::exp({0, 0, kPi / 2});
    const SO3d stepped = quarter + Vector3d{0.1, 0, 0};
    EXPECT_LT(largest(stepped.matrix() - (SO3d::exp({0, 0.1, 0}) * quarter).matrix()), 1e-15);
    EXPECT_LT((stepped - quarter - Vector3d{0.1, 0, 0}).norm(), 1e-15);
}

TEST(SO3, HasLengthOne) {
    EXPECT_EQ(SO3d(Eigen::Quaterniond(2, 0, 0, 0)).quaternion().w(), 1);
}

using Jet = ceres::Jet<double, 3>;

/// v + d, of which ceres::Jet finds the derivatives by d at d = 0.
Eigen::Vector3<Jet> variable(const Vector3d& v) {
    return {Jet(v.x(), 0), Jet(v.y(), 1), Jet(v.z(), 2)};
}

Matrix3d derivative(const Eigen::Vector3<Jet>& y) {
    return (Matrix3d() << y.x().v, y.y().v, y.z().v).finished().transpose();
}

TEST(SO3, HasDerivatives) {
    auto vectors = rotation_vectors();
    vectors.emplace_back(Vector3d::Zero());
    const Vector3d p{1, 2, 3};
    for (const Vector3d& v : vectors) {
        // R exp(d) p = R (p + d x p) for small d
        const SO3d r = SO3d::exp(v);
        const Matrix3d turned = derivative((r.cast<Jet>() + variable(Vector3d::Zero())) *
                                           Eigen::Vector3<Jet>(p.cast<Jet>()));
        EXPECT_LT(largest(turned + r.matrix() * cross_matrix(p)), 1e-14) << v;
        // log undoes exp
        const Matrix3d undone = derivative(SO3<Jet>::exp(variable(v)).log());
        EXPECT_LT(largest(undone - Matrix3d::Identity()), 2e-15) << v;
    }
}

}  // namespace
}  // namespace mipe
