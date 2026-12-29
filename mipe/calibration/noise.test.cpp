#include <mipe/calibration/noise.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <numbers>
#include <random>
#include <stdexcept>
#include <vector>

namespace mipe {
namespace {

using Eigen::Vector3d;

std::vector<Vector3d> readings(std::size_t count, const Vector3d& sd) {
    std::mt19937_64 random(1);
    std::normal_distribution<double> normal;
    std::vector<Vector3d> all(count);
    for (Vector3d& reading : all) {
        reading = sd.cwiseProduct(Vector3d::NullaryExpr([&] { return normal(random); }));
    }
    return all;
}

TEST(WhiteNoise, IsWhatOneFindsByHand) {
    std::vector<Vector3d> few;
    for (const double x : {1, 3, 2, 6}) {
        few.emplace_back(x, 0, -10 * x);
    }
    // One with the next: differences 2, -1, 4. Half their mean square is 21 / 3 / 2.
    EXPECT_LT((white_noise(few, 1) - Vector3d(3.5, 0, 350)).norm(), 1e-12);
    // Pairs: means 2 and 4, half the square of their difference is 2, and one reading scatters
    // twice as much.
    EXPECT_LT((white_noise(few, 2) - Vector3d(4, 0, 400)).norm(), 1e-12);
}

TEST(WhiteNoise, DoesNotDependOnTheSizeOfAGroup) {
    const Vector3d sd(1, 2, 0.5);
    const auto many = readings(100'000, sd);
    for (const int group : {1, 10}) {
        const Vector3d ratio = white_noise(many, group).cwiseQuotient(sd.cwiseAbs2());
        EXPECT_LT((ratio - Vector3d::Ones()).cwiseAbs().maxCoeff(), 0.05) << group;
    }
}

TEST(WhiteNoise, LeavesOutAnOffsetAndATremblingWithinAGroup) {
    auto many = readings(100'000, Vector3d::Ones());
    for (std::size_t i = 0; i < many.size(); ++i) {
        const double phase = 2 * std::numbers::pi * static_cast<double>(i) / 20;
        many[i] += Vector3d(1000, 10 * std::sin(phase), 0);
    }
    const Vector3d found = white_noise(many, 100);
    EXPECT_LT((found - Vector3d::Ones()).cwiseAbs().maxCoeff(), 0.15);
    EXPECT_GT(white_noise(many, 1).y(), 3);
}

TEST(WhiteNoise, NeedsTwoGroups) {
    EXPECT_NO_THROW(white_noise(readings(20, Vector3d::Ones()), 10));
    EXPECT_THROW(white_noise(readings(19, Vector3d::Ones()), 10), std::runtime_error);
    EXPECT_THROW(white_noise({}, 1), std::runtime_error);
    EXPECT_THROW(white_noise(readings(20, Vector3d::Ones()), 0), std::runtime_error);
}

}  // namespace
}  // namespace mipe
