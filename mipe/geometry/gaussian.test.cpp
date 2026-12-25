#include <mipe/geometry/gaussian.hpp>
#include <mipe/geometry/se3.hpp>

#include <gtest/gtest.h>

#include <concepts>

namespace mipe {
namespace {

static_assert(std::same_as<Covariance<SE3d>, Eigen::Matrix<double, 6, 6>>);
static_assert(std::same_as<Covariance<Eigen::VectorXd>, Eigen::MatrixXd>);

TEST(Gaussian, TakesItsTypeFromTheMean) {
    const Gaussian field{Eigen::Vector3d(1, 2, 3), Eigen::Matrix3d::Identity()};
    static_assert(std::same_as<decltype(field), const Gaussian<Eigen::Vector3d>>);
    EXPECT_EQ(field.mean.z(), 3);
    EXPECT_EQ(field.covariance.trace(), 3);
}

}  // namespace
}  // namespace mipe
