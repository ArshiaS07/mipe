#include <mipe/geometry/se3.hpp>

#include <ceres/jet.h>
#include <gtest/gtest.h>

#include <numbers>

namespace mipe {
namespace {

using Eigen::Vector3d;
using Vector6d = Eigen::Vector<double, 6>;

const SE3d kAB{SO3d::exp({0.3, -1.2, 0.7}), {1, -2, 0.5}};
const SE3d kBC{SO3d::exp({2.0, 0.4, -0.5}), {-0.3, 0.1, 4}};

double largest(const auto& matrix) {
    return matrix.cwiseAbs().maxCoeff();
}

/// The 4 x 4 matrix that does the same to (x, y, z, 1).
Eigen::Matrix4d matrix(const SE3d& pose) {
    Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
    m.topLeftCorner<3, 3>() = pose.rotation.matrix();
    m.topRightCorner<3, 1>() = pose.translation;
    return m;
}

TEST(SE3, DoesWhatItsMatrixDoes) {
    const Vector3d p{1, 2, 3};
    EXPECT_LT(largest(matrix(kAB * kBC) - matrix(kAB) * matrix(kBC)), 2e-15);
    EXPECT_LT(largest(matrix(kAB.inverse()) - matrix(kAB).inverse()), 2e-15);
    EXPECT_LT(((kAB * p).homogeneous() - matrix(kAB) * p.homogeneous()).norm(), 2e-15);
}

TEST(SE3, IsTheIdentityAtFirst) {
    EXPECT_EQ(matrix(SE3d{}), Eigen::Matrix4d::Identity());
}

TEST(SE3, AStepTurnsInTheInnerFrameAndMovesInTheOuter) {
    // After a quarter turn about z, its own x axis points along y.
    const SE3d quarter{SO3d::exp({0, 0, std::numbers::pi / 2}), {1, 2, 3}};
    const Vector6d step{{0.1, 0, 0, 10, 20, 30}};
    const SE3d stepped = quarter + step;
    EXPECT_LT((stepped.rotation - SO3d::exp({0, 0.1, 0}) * quarter.rotation).norm(), 1e-15);
    EXPECT_EQ(stepped.translation, Vector3d(11, 22, 33));
    EXPECT_LT((stepped - quarter - step).norm(), 1e-15);
}

TEST(SE3, HasDerivatives) {
    // (R exp(d) (p) + t + s) = R p + t + R (d x p) + s for small steps (d, s)
    using Jet = ceres::Jet<double, 6>;
    Eigen::Vector<Jet, 6> step;
    for (int i = 0; i < 6; ++i) {
        step[i] = Jet(0, i);
    }
    const Vector3d p{1, 2, 3};
    const Eigen::Vector3<Jet> moved = (kAB.cast<Jet>() + step) * Eigen::Vector3<Jet>(p.cast<Jet>());
    const Vector3d value{moved.x().a, moved.y().a, moved.z().a};
    EXPECT_LT((value - kAB * p).norm(), 2e-15);
    for (int i = 0; i < 6; ++i) {
        const Vector3d axis = Vector3d::Unit(i % 3);
        const Vector3d derivative{moved.x().v[i], moved.y().v[i], moved.z().v[i]};
        EXPECT_LT((derivative - (i < 3 ? kAB.rotation * axis.cross(p) : axis)).norm(), 2e-15) << i;
    }
}

}  // namespace
}  // namespace mipe
