#include <mipe/models/magnet.hpp>

#include <gtest/gtest.h>

#include <numbers>

namespace mipe {
namespace {

using Eigen::Vector3d;

const Magnetd kMagnet{.position = {0.02, -0.01, 0.03}, .moment = {0.1, -0.05, 0.12}};

TEST(Magnet, IsTwiceAsStrongBeforeItselfAsBesideIt) {
    // mu0 / 4 pi * m / r^3 = 1e-7 * 0.2 / 0.1^3 = 20 uT
    const Magnetd magnet{.position = {0, 0, 0.5}, .moment = {0, 0, 0.2}};
    EXPECT_LT((field(magnet, Vector3d(0, 0, 0.6)) - Vector3d(0, 0, 40e-6)).norm(), 1e-18);
    EXPECT_LT((field(magnet, Vector3d(0, 0, 0.4)) - Vector3d(0, 0, 40e-6)).norm(), 1e-18);
    EXPECT_LT((field(magnet, Vector3d(0.1, 0, 0.5)) - Vector3d(0, 0, -20e-6)).norm(), 1e-18);
}

TEST(Magnet, HasTheSlopeOfItsPotentialAsItsField) {
    // B = -grad(mu0 / 4 pi * m . r / r^3), the other way to write it
    const Vector3d place(0.06, 0.02, -0.02);
    const auto potential = [&](const Vector3d& at) {
        const Vector3d r = at - kMagnet.position;
        return 1e-7 * kMagnet.moment.dot(r) / (r.squaredNorm() * r.norm());
    };
    constexpr double kStep = 1e-5;
    Vector3d slope;
    for (int i = 0; i < 3; ++i) {
        const Vector3d step = kStep * Vector3d::Unit(i);
        slope[i] = (potential(place + step) - potential(place - step)) / (2 * kStep);
    }
    const Vector3d found = field(kMagnet, place);
    EXPECT_LT((found + slope).norm(), 1e-6 * found.norm());
}

TEST(Magnet, IsCarriedByItsFrame) {
    // The frame b stands at (1, 0, 0) of a, a quarter turn about z: its x axis is the y axis of a.
    const SE3d ab{SO3d::exp({0, 0, std::numbers::pi / 2}), {1, 0, 0}};
    const Magnetd found = ab * Magnetd{.position = {0.2, 0, 0.3}, .moment = {0.1, 0, 0.5}};
    EXPECT_LT((found.position - Vector3d(1, 0.2, 0.3)).norm(), 1e-15);
    EXPECT_LT((found.moment - Vector3d(0, 0.1, 0.5)).norm(), 1e-15);
}

TEST(Magnet, HasOneFieldInWhateverFrameItIsSeen) {
    const SE3d ab{SO3d::exp({0.3, -0.5, 1.1}), {0.2, -0.1, 0.4}};
    const Vector3d place(0.06, 0.02, -0.02);
    const Vector3d found = field(ab * kMagnet, ab * place);
    EXPECT_LT((found - ab.rotation * field(kMagnet, place)).norm(), 1e-14 * found.norm());
}

}  // namespace
}  // namespace mipe
