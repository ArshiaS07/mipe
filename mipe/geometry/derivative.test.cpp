#include <mipe/geometry/derivative.hpp>

#include <mipe/geometry/numerical_derivative.hpp>
#include <mipe/geometry/se3.hpp>

#include <gtest/gtest.h>

namespace mipe {
namespace {

using Eigen::Vector3d;

/// Two numbers from three.
constexpr auto kFunction = []<class T>(const Eigen::Vector3<T>& x) {
    return Eigen::Vector2<T>(5.0 + 2.0 * x[0] - 3.0 * x[2], exp(x[1]) * (x[0] + 4.0));
};
const Vector3d kPlace(1, 0, 7);
const Eigen::Matrix<double, 2, 3> kByHand{{2, 0, -3}, {1, 5, 0}};

TEST(Derivative, HasARowForEachNumberOfTheResult) {
    EXPECT_LT((derivative(kFunction, kPlace) - kByHand).norm(), 1e-15);
}

TEST(Derivative, IsAlsoFoundByTrying) {
    EXPECT_LT((numerical_derivative(kFunction, kPlace) - kByHand).norm(), 1e-9);
}

TEST(Derivative, IsTakenByTheStepsOfAPose) {
    // Something 2 m along the x axis of the pose. A turn about z moves it along y.
    const auto moved = []<class T>(const SE3<T>& pose) {
        return pose * Eigen::Vector3<T>(T(2), T(0), T(0));
    };
    const Eigen::Matrix<double, 3, 6> found = derivative(moved, SE3d{SO3d(), {0, 0, 1}});
    EXPECT_LT((found.col(2) - Vector3d(0, 2, 0)).norm(), 1e-15);
    EXPECT_LT((found.rightCols<3>() - Eigen::Matrix3d::Identity()).norm(), 1e-15);
}

TEST(Derivative, OfAPoseIsAStepOfIt) {
    // To turn a, and then by b, is to turn by b and then by a seen from there.
    const SO3d a = SO3d::exp({0.3, -0.5, 1.1});
    const SO3d b = SO3d::exp({-0.7, 0.2, 0.4});
    const auto turned_on = [&]<class T>(const SO3<T>& r) { return r * b.cast<T>(); };
    EXPECT_LT((derivative(turned_on, a) - b.inverse().matrix()).norm(), 1e-15);
    EXPECT_LT((numerical_derivative(turned_on, a) - b.inverse().matrix()).norm(), 1e-9);
}

}  // namespace
}  // namespace mipe
