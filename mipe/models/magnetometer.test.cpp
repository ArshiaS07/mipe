#include <mipe/models/magnetometer.hpp>

#include <mipe/geometry/derivative.hpp>
#include <mipe/geometry/numerical_derivative.hpp>

#include <gtest/gtest.h>

#include <numbers>

namespace mipe {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;

/// A quarter turn about x: its y axis points up.
const Magnetometer kSensor{
    .id = SensorId{7},
    .pose = {SO3d::exp({std::numbers::pi / 2, 0, 0}), {0.5, 0, 0}},
    .transducer = {.response = Matrix3d{{2, 0.25, 0}, {0.25, 0.5, 0}, {0, 0, 1}},
                   .offset = {1e-6, 2e-6, 3e-6},
                   .noise = {},
                   .range = 340e-6,
                   .rate = 80}};

TEST(Magnetometer, SaysTheFieldAlongItsOwnAxes) {
    // 10 cm above it a magnet that points up: 1e-7 * 2 * 0.2 / 0.1^3 = 40 uT, up, so along its y.
    const Magnetd magnet{.position = {0.5, 0, 0.1}, .moment = {0, 0, 0.2}};
    const Vector3d expected(0.25 * 40e-6 + 1e-6, 0.5 * 40e-6 + 2e-6, 3e-6);
    EXPECT_LT((reading(kSensor, magnet) - expected).norm(), 1e-18);
}

TEST(Magnetometer, SaysTheSameIfTheWholeRigStandsSomewhereElse) {
    const SE3d away{SO3d::exp({0.3, -0.5, 1.1}), {0.2, -0.1, 0.4}};
    const Magnetd magnet{.position = {0.53, -0.02, 0.06}, .moment = {0.1, -0.05, 0.12}};
    Magnetometer sensor = kSensor;
    sensor.pose = away * kSensor.pose;
    EXPECT_LT((reading(sensor, away * magnet) - reading(kSensor, magnet)).norm(), 1e-18);
}

TEST(Magnetometer, HasDerivativesByThePoseOfTheCapsule) {
    const SE3d capsule{SO3d::exp({2.0, 0.4, -0.5}), {0.52, 0.03, 0.05}};
    const Magnetd magnet{.position = {0.01, 0, 0.02}, .moment = {-0.15, 0.02, -0.05}};
    const auto said = [&](const auto& pose) { return reading(kSensor, pose * magnet); };
    const Eigen::Matrix<double, 3, 6> found = derivative(said, capsule);
    EXPECT_LT((found - numerical_derivative(said, capsule)).norm(), 1e-6 * found.norm());
}

}  // namespace
}  // namespace mipe
