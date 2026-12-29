#include <mipe/geometry/se3.hpp>
#include <mipe/samples/interpolate.hpp>

#include <gtest/gtest.h>

#include <vector>

namespace mipe {
namespace {

using namespace std::chrono_literals;

constexpr Time kStart{1000s};
const std::vector<Stamped<SE3d>> kPath{
    {kStart, {SO3d(), {0, 0, 0}}},
    {kStart + 10ms, {SO3d::exp({0, 0, 0.4}), {1, 2, 3}}},
    {kStart + 30ms, {SO3d::exp({0, 0, 0.4}) * SO3d::exp({0.8, 0, 0}), {5, 2, 3}}},
};

TEST(Interpolate, GivesTheRowsThemselvesAtTheirTimes) {
    for (const auto& [time, pose] : kPath) {
        const SE3d found = interpolate<SE3d>(kPath, time).value();
        EXPECT_EQ(found.translation, pose.translation);
        EXPECT_EQ(found.rotation.quaternion(), pose.rotation.quaternion());
    }
}

TEST(Interpolate, GoesAPartOfTheStepBetweenTwoRows) {
    const SE3d quarter = interpolate<SE3d>(kPath, kStart + 15ms).value();
    const SE3d right{SO3d::exp({0, 0, 0.4}) * SO3d::exp({0.2, 0, 0}), {2, 2, 3}};
    EXPECT_LT((quarter - right).norm(), 1e-15);
}

TEST(Interpolate, HasNothingOutsideThePath) {
    EXPECT_FALSE(interpolate<SE3d>(kPath, kStart - 1ns));
    EXPECT_FALSE(interpolate<SE3d>(kPath, kStart + 30ms + 1ns));
    EXPECT_FALSE(interpolate<SE3d>({}, kStart));
}

}  // namespace
}  // namespace mipe
