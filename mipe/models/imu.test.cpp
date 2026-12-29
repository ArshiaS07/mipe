#include <mipe/models/imu.hpp>

#include <mipe/geometry/derivative.hpp>
#include <mipe/geometry/numerical_derivative.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <ranges>

namespace mipe {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;
using namespace std::chrono_literals;

const Earth kStill{.gravity = {0, 0, -10}, .rate = Vector3d::Zero()};

static_assert(Manifold<State<double>>);

TEST(ImuState, GoesFromOneToAnotherInOneStep) {
    const State<double> from{.pose = {SO3d::exp({0.3, -1.2, 0.7}), {1, 2, 3}},
                             .velocity = {4, 5, 6}};
    const State<double> to{.pose = {from.pose.rotation * SO3d::exp({0.1, 0.2, 0.3}), {2, 4, 6}},
                           .velocity = {8, 10, 12}};
    const Tangent<State<double>> step{0.1, 0.2, 0.3, 1, 2, 3, 4, 5, 6};
    EXPECT_LT((to - from - step).norm(), 1e-14);
    EXPECT_LT((from + step - to).norm(), 1e-14);
    EXPECT_LT((from.cast<float>().cast<double>() - from).norm(), 1e-6);
}

TEST(Imu, FeelsTheGroundAndTheEarthAtRest) {
    // It lies on its side: its x axis points up, which is where the axis of the Earth points too.
    const State<double> rest{.pose = {SO3d::exp({0, -std::numbers::pi / 2, 0}), {1, 2, 3}}};
    const Earth earth{.gravity = {0, 0, -10}, .rate = {0, 0, 7e-5}};
    const Motiond found = motion_between(rest, rest, 2s, earth);
    EXPECT_EQ(found.duration, 2s);
    EXPECT_LT((found.angle - Vector3d(14e-5, 0, 0)).norm(), 1e-14);
    EXPECT_LT((found.velocity - Vector3d(20, 0, 0)).norm(), 1e-14);

    const State<double> after = moved(rest, found, earth);
    EXPECT_LT((after - rest).norm(), 1e-14);
}

TEST(Imu, FeelsNothingWhileItFlies) {
    // Thrown forward and up. After a second it is as high as before, and falls as fast as it rose.
    const State<double> thrown{.pose = {SO3d::exp({0.3, -1.2, 0.7}), {1, 2, 3}},
                               .velocity = {2, 0, 5}};
    const Motiond nothing{.duration = 1s, .angle = Vector3d::Zero(), .velocity = Vector3d::Zero()};
    const State<double> found = moved(thrown, nothing, kStill);
    const State<double> caught{.pose = {thrown.pose.rotation, {3, 2, 3}}, .velocity = {2, 0, -5}};
    EXPECT_LT((found - caught).norm(), 1e-14);

    const Motiond back = motion_between(thrown, found, 1s, kStill);
    EXPECT_LT(back.angle.norm() + back.velocity.norm(), 1e-14);
}

TEST(Imu, GoesRoundWithATurntable) {
    // At 0.1 m from the middle, 2 rad/s, its x axis outwards. It feels the same all the time, and
    // after 10 s it is where the table has taken it.
    constexpr double kRadius = 0.1;
    constexpr double kRate = 2;
    const auto on_the_table = [&](double seconds) {
        const double angle = kRate * seconds;
        const Vector3d outwards(std::cos(angle), std::sin(angle), 0);
        const Vector3d along(-std::sin(angle), std::cos(angle), 0);
        return State<double>{.pose = {SO3d::exp({0, 0, angle}), kRadius * outwards},
                             .velocity = kRate * kRadius * along};
    };
    const double angle = kRate * 2.5e-3;
    const Motiond always{.duration = 2500us,
                         .angle = {0, 0, angle},
                         .velocity = {-kRate * kRadius * std::sin(angle),
                                      kRate * kRadius * (std::cos(angle) - 1), 10 * 2.5e-3}};
    const Motiond found = motion_between(on_the_table(3), on_the_table(3.0025), 2500us, kStill);
    EXPECT_LT((found.angle - always.angle).norm(), 1e-14);
    EXPECT_LT((found.velocity - always.velocity).norm(), 1e-14);

    const State<double> end =
        std::ranges::fold_left(std::views::repeat(always, 4000), on_the_table(0),
                               [](const State<double>& state, const Motiond& motion) {
                                   return moved(state, motion, kStill);
                               });
    EXPECT_LT((end.pose - on_the_table(10).pose).norm(), 1e-6);
    EXPECT_LT((end.velocity - on_the_table(10).velocity).norm(), 1e-10);
}

/// Something that swings to and fro while it turns about all axes.
SE3d swinging(double seconds) {
    const auto wave = [&](double size, double rate) { return size * std::sin(rate * seconds); };
    return {SO3d::exp({wave(0.9, 2), 0, 0}) * SO3d::exp({0, wave(0.7, 3), wave(1.1, 1.5)}),
            {wave(0.1, 4), wave(0.2, 3), wave(0.1, 5)}};
}

TEST(Imu, AddsUpWhatItFeelsAtEveryMoment) {
    // The definition, in 2000 small pieces: the rate, and the force in the axes of that moment,
    // turned into the first ones.
    constexpr double kPiece = 0.5 / 2000;  // s
    const auto velocity = [](double seconds) {
        constexpr double kStep = 1e-5;
        return Vector3d(
            (swinging(seconds + kStep).translation - swinging(seconds - kStep).translation) /
            (2 * kStep));
    };
    const auto added_up = [&](const Earth& earth) {
        SO3d turned;
        Vector3d gained = Vector3d::Zero();
        for (int i = 0; i < 2000; ++i) {
            const double middle = (i + 0.5) * kPiece;
            const SO3d to_base = swinging(middle).rotation;
            const Vector3d angle = swinging(middle + kPiece / 2).rotation -
                                   swinging(middle - kPiece / 2).rotation +
                                   to_base.inverse() * Vector3d(kPiece * earth.rate);
            const Vector3d force =
                to_base.inverse() *
                Vector3d((velocity(middle + kPiece / 2) - velocity(middle - kPiece / 2)) / kPiece -
                         earth.gravity);
            gained += (turned + Vector3d(angle / 2)) * Vector3d(kPiece * force);
            turned = turned + angle;
        }
        return Motiond{.duration = 500ms, .angle = turned.log(), .velocity = gained};
    };
    const State<double> from{.pose = swinging(0), .velocity = velocity(0)};
    const State<double> to{.pose = swinging(0.5), .velocity = velocity(0.5)};

    const Motiond found = motion_between(from, to, 500ms, kStill);
    const Motiond expected = added_up(kStill);
    EXPECT_GT(expected.angle.norm(), 1);
    EXPECT_LT((found.angle - expected.angle).norm(), 1e-6);
    EXPECT_LT((found.velocity - expected.velocity).norm(), 1e-6);

    // An Earth that turns 3000 times as fast. Then only the angle is right, for so long a motion.
    const Earth fast{.gravity = kStill.gravity, .rate = {0.1, -0.05, 0.2}};
    EXPECT_LT((motion_between(from, to, 500ms, fast).angle - added_up(fast).angle).norm(), 1e-6);
}

TEST(Imu, LeadsFromTheOneStateToTheOther) {
    const State<double> from{.pose = swinging(0.3), .velocity = {0.3, -0.2, 0.1}};
    const State<double> to{.pose = swinging(0.7), .velocity = {-0.1, 0.4, 0.2}};
    const Earth earth{.gravity = {0.1, -0.2, -9.8}, .rate = {0.1, -0.05, 0.2}};
    const State<double> found = moved(from, motion_between(from, to, 400ms, earth), earth);
    EXPECT_LT((found.pose.rotation - to.pose.rotation).norm(), 1e-14);
    EXPECT_LT((found.velocity - to.velocity).norm(), 1e-14);
}

TEST(Imu, AddsUpItsOffsetsToo) {
    const auto transducer = [](const Matrix3d& response, const Vector3d& offset) {
        return Transducer{
            .response = response, .offset = offset, .noise = {}, .range = 100, .rate = 400};
    };
    const Imu imu{.pose = {},
                  .gyroscope = transducer(Matrix3d{{2, 0.5, 0}, {0.5, 1, 0}, {0, 0, 1}}, {1, 2, 3}),
                  .accelerometer =
                      transducer(Matrix3d{{1, 0, 0}, {0.5, 1, 0}, {0, 0, 4}}, {10, 20, 30})};
    const Motiond motion{.duration = 100ms, .angle = {1, 0, 0}, .velocity = {2, 0, 0}};
    const Motiond said = reading(imu, motion);
    EXPECT_EQ(said.duration, 100ms);
    EXPECT_LT((said.angle - Vector3d(2.1, 0.7, 0.3)).norm(), 1e-14);
    EXPECT_LT((said.velocity - Vector3d(3, 3, 3)).norm(), 1e-14);

    const Motiond back = truth(imu, said);
    EXPECT_EQ(back.duration, 100ms);
    EXPECT_LT((back.angle - motion.angle).norm(), 1e-14);
    EXPECT_LT((back.velocity - motion.velocity).norm(), 1e-14);
}

TEST(Imu, HasDerivativesByItsStateAndByWhatItSays) {
    const State<double> from{.pose = swinging(0.3), .velocity = {0.3, -0.2, 0.1}};
    const Motiond motion{.duration = 100ms, .angle = {0.2, -0.3, 0.1}, .velocity = {0.5, 0.1, 1}};
    const Earth earth{.gravity = {0.1, -0.2, -9.8}, .rate = {0.1, -0.05, 0.2}};
    const auto from_there = [&]<class T>(const State<T>& state) {
        return moved(state,
                     Motion<T>{.duration = motion.duration,
                               .angle = motion.angle.cast<T>(),
                               .velocity = motion.velocity.cast<T>()},
                     earth);
    };
    const Eigen::Matrix<double, 9, 9> by_state = derivative(from_there, from);
    EXPECT_LT((by_state - numerical_derivative(from_there, from)).norm(), 1e-8 * by_state.norm());

    // The angle and then the velocity
    const auto with_it = [&]<class T>(const Eigen::Vector<T, 6>& said) {
        return moved(from.cast<T>(),
                     Motion<T>{.duration = motion.duration,
                               .angle = said.template head<3>(),
                               .velocity = said.template tail<3>()},
                     earth);
    };
    Eigen::Vector<double, 6> said;
    said << motion.angle, motion.velocity;
    const Eigen::Matrix<double, 9, 6> by_motion = derivative(with_it, said);
    EXPECT_LT((by_motion - numerical_derivative(with_it, said)).norm(), 1e-8 * by_motion.norm());
}

}  // namespace
}  // namespace mipe
