#include <mipe/simulation/curve.hpp>

#include <mipe/geometry/derivative.hpp>
#include <mipe/geometry/numerical_derivative.hpp>
#include <mipe/geometry/se3.hpp>

#include <gtest/gtest.h>

#include <ranges>
#include <vector>

namespace mipe {
namespace {

using namespace std::chrono_literals;

using Number = Eigen::Vector<double, 1>;
using Step = Tangent<SE3d>;

constexpr double kSpacing = 0.02;  // s

/// Points that turn and move to all sides.
std::vector<SE3d> winding() {
    std::vector<SE3d> points{{SO3d::exp({0.4, 1, -2}), {1, 2, 3}}};
    for (const Step& step :
         {Step{0.3, -0.2, 0.5, 0.1, 0.2, -0.4}, Step{-0.6, 0.1, 0.2, 0.3, 0, 0.1},
          Step{0.2, 0.7, -0.1, -0.2, 0.5, 0.3}, Step{0.1, 0.2, 0.9, 0, -0.3, 0.2},
          Step{-0.4, 0.3, 0.1, 0.2, 0.1, -0.6}}) {
        points.push_back(points.back() + step);
    }
    return points;
}

TEST(Curve, GoesThroughPointsThatGoOnEvenly) {
    // Along a screw: straight on, and an even turn about one axis
    const SE3d start{SO3d::exp({0.4, 1, -2}), {1, 2, 3}};
    const Step step{0.3, -0.2, 0.5, 0.1, 0.2, -0.4};
    const Curve curve(std::views::iota(0, 8) | std::views::transform([&](int i) {
                          return start + Step(i * step);
                      }) | std::ranges::to<std::vector>(),
                      20ms);
    for (const double at : {1.0, 1.3, 2.0, 3.75, 5.999}) {
        EXPECT_LT((curve(at * kSpacing) - (start + Step(at * step))).norm(), 1e-14) << at;
    }
}

TEST(Curve, CutsACorner) {
    // The basis functions of a cubic B-spline are 1/6, 4/6, 1/6 at the points, and 1/48, 23/48,
    // 23/48, 1/48 in the middle between two.
    const Curve<Number> curve({Number(0), Number(0), Number(0), Number(48), Number(48), Number(48)},
                              20ms);
    const auto at = [&](double points) { return curve(points * kSpacing)[0]; };
    EXPECT_NEAR(at(1), 0, 1e-12);
    EXPECT_NEAR(at(1.5), 1, 1e-12);
    EXPECT_NEAR(at(2), 8, 1e-12);
    EXPECT_NEAR(at(2.5), 24, 1e-12);
    EXPECT_NEAR(at(3), 40, 1e-12);
    EXPECT_NEAR(at(3.5), 47, 1e-12);
    EXPECT_NEAR(at(4), 48, 1e-12);
}

TEST(Curve, HasNoJumpInItsSpeedAndAcceleration) {
    const Curve curve(winding(), 20ms);
    const auto speed = [&](double seconds) {
        return derivative([&](const auto& t) { return curve(t[0]); }, Number(seconds))
            .col(0)
            .eval();
    };
    constexpr double kShort = 1e-7;
    for (int i = 0; i < 6; ++i) {
        const double at = i * kSpacing;
        const Step before = (speed(at - kShort) - speed(at - 2 * kShort)) / kShort;
        const Step after = (speed(at + 2 * kShort) - speed(at + kShort)) / kShort;
        EXPECT_LT((curve(at + kShort) - curve(at - kShort)).norm(), 1e-4) << i;
        EXPECT_LT((speed(at + kShort) - speed(at - kShort)).norm(), 1e-3) << i;
        EXPECT_LT((after - before).norm(), 1e-2 * (1 + after.norm())) << i;
    }
}

TEST(Curve, HasDerivatives) {
    const Curve curve(winding(), 20ms);
    const auto by_time = [&](const auto& t) { return curve(t[0]); };
    for (const double at : {0.5, 1.2, 2.9, 4.4}) {
        const Number seconds(at * kSpacing);
        const Step found = derivative(by_time, seconds);
        EXPECT_GT(found.norm(), 10);
        EXPECT_LT((found - numerical_derivative(by_time, seconds)).norm(), 1e-3) << at;
    }
}

TEST(Curve, RestsBeforeTheFirstPointAndAfterTheLast) {
    const std::vector<SE3d> points = winding();
    const Curve curve(points, 20ms);
    EXPECT_LT((curve(-1.0) - points.front()).norm(), 1e-15);
    EXPECT_LT((curve(1.0) - points.back()).norm(), 1e-15);
    EXPECT_LT((Curve(std::vector{points.front()}, 20ms)(0.01) - points.front()).norm(), 1e-15);
}

}  // namespace
}  // namespace mipe
