#include <mipe/calibration/magnetometer.hpp>

#include <mipe/calibration/made_up_rig.hpp>
#include <mipe/models/transducer.hpp>

#include <gtest/gtest.h>

#include <random>
#include <vector>

namespace mipe {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;

constexpr double kNoise = 0.35e-6;  // T

const MagnetometerFit kTruth{
    .position = {0.06, 0.01, 0.052},
    .gain = 0.16 * Matrix3d{{0.02, 1.01, -0.03}, {-0.98, 0.01, 0.05}, {0.04, 0.02, 0.99}},
    .offset = {-15e-6, 25e-6, 30e-6},
    .magnet = {.position = {0.04, 0.005, 0.3}, .moment = Vector3d(-0.9, 0.1, -0.3).normalized()},
};

Vector3d expected(const MagnetometerFit& x, const SE3d& flange) {
    return reading(x.gain, x.offset, field(flange * x.magnet, x.position));
}

/// What a sensor says every 0.5 s while the magnet goes over it, in a frame that sees the robot's
/// base like this.
std::vector<Observation> observations(const MagnetometerFit& truth, double noise = 0,
                                      const SE3d& base = {}) {
    std::mt19937_64 random(1);
    std::normal_distribution<double> normal;
    std::vector<Observation> all;
    for (int i = 0; i < 50; ++i) {
        const SE3d flange = base * made_up_path(4 + 0.5 * i);
        const Vector3d scatter = noise * Vector3d::NullaryExpr([&] { return normal(random); });
        all.push_back({flange, expected(truth, flange) + scatter});
    }
    return all;
}

void expect_equal(const MagnetometerFit& found, const MagnetometerFit& truth) {
    EXPECT_LT((found.position - truth.position).norm(), 1e-8);
    EXPECT_LT((found.gain - truth.gain).norm(), 1e-8);
    EXPECT_LT((found.offset - truth.offset).norm(), 1e-12);
    EXPECT_LT((found.magnet.position - truth.magnet.position).norm(), 1e-8);
    EXPECT_LT((found.magnet.moment - truth.magnet.moment).norm(), 1e-8);
}

TEST(MagnetometerFit, SearchIsExactIfTheSensorIsOnTheGrid) {
    // The grid has steps of 30 mm around the magnet's place at the strongest reading. The offset
    // makes that reading a small one. All is seen from where the flange was then, so the magnet was
    // in the middle of the grid to the last digit, and its field is infinite there.
    const SE3d base = made_up_path(9).inverse();
    MagnetometerFit truth = kTruth;
    truth.position = truth.magnet.position + Vector3d(-0.03, 0, 0.03);
    truth.offset.setZero();
    truth.offset = -0.5 * expected(truth, SE3d());
    expect_equal(search(observations(truth, 0, base), truth.magnet.position), truth);
}

TEST(MagnetometerFit, IsFoundFromTheMagnetsPlaceAlone) {
    const auto seen = observations(kTruth);
    const MagnetometerFit start = search(seen, kTruth.magnet.position);
    EXPECT_GT(start.gain.determinant(), 0);
    EXPECT_EQ(start.magnet.position, kTruth.magnet.position);
    expect_equal(fit(seen, start), kTruth);
}

TEST(MagnetometerFit, IsFoundIfTheMagnetIsFourCentimetresBesideItsPlace) {
    const auto seen = observations(kTruth);
    const MagnetometerFit start =
        search(seen, kTruth.magnet.position + Vector3d(0.02, -0.03, 0.02));
    expect_equal(fit(seen, start), kTruth);
}

TEST(MagnetometerFit, FitsTheReadingsBetterThanTheTruthDoes) {
    // With noise the least sum of squares is below that of the truth, by chi squared with as many
    // degrees of freedom as there are unknowns. In 99.8 of 100 cases it is within these limits.
    const auto seen = observations(kTruth, kNoise);
    const auto squares = [&](const MagnetometerFit& x) {
        double sum = 0;
        for (const auto& [flange, field] : seen) {
            sum += ((expected(x, flange) - field) / kNoise).squaredNorm();
        }
        return sum;
    };
    const double twenty_unknowns = squares(kTruth) - squares(fit(seen, kTruth));
    EXPECT_GT(twenty_unknowns, 5.9);
    EXPECT_LT(twenty_unknowns, 45.3);
    const double fifteen_unknowns = squares(kTruth) - squares(fit_to_magnet(seen, kTruth));
    EXPECT_GT(fifteen_unknowns, 3.5);
    EXPECT_LT(fifteen_unknowns, 37.7);
}

TEST(MagnetometerFit, LeavesAMagnetThatIsKnownWhereItIs) {
    MagnetometerFit start = kTruth;
    start.position += Vector3d(0.01, -0.005, 0.005);
    start.gain *= 1.1;
    start.offset.setZero();
    const auto seen = observations(kTruth);
    expect_equal(fit_to_magnet(seen, start), kTruth);

    start.magnet.position.x() += 1e-3;
    const MagnetometerFit found = fit_to_magnet(seen, start);
    EXPECT_EQ(found.magnet.position, start.magnet.position);
    EXPECT_EQ(found.magnet.moment, start.magnet.moment);
}

}  // namespace
}  // namespace mipe
